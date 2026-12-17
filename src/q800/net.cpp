/*
 * net.cpp - libslirp on a thread of its own; see net.h.
 *
 * Copyright (C) 2026 MacPhoenix contributors.
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * libslirp isn't thread safe, so only run() calls it: frames from the guest
 * wait in a queue, and a pipe wakes the thread out of poll(). Its timer
 * callbacks serve only IPv6, which is off.
 */
#include "net.h"

#ifndef Q800_SLIRP
namespace q800 {
std::unique_ptr<Net> Net::create(std::function<void(const uint8_t *, size_t)>, const std::vector<std::pair<int, int>> &) { return nullptr; }
}
#else
#include <arpa/inet.h>
#include <chrono>
#include <cerrno>
#include <cstdio>
#include <fcntl.h>
#include <mutex>
#include <poll.h>
#include <libslirp.h>
#include <sys/socket.h>
#include <thread>
#include <unistd.h>

namespace q800 {
namespace {

class SlirpNet final : public Net
{
public:
    SlirpNet(std::function<void(const uint8_t *, size_t)> receive, const std::vector<std::pair<int, int>> &forwards)
        : receive_(std::move(receive))
    {
        if(pipe(wake_)) wake_[0] = wake_[1] = -1;
        for(int fd : wake_) { fcntl(fd, F_SETFL, O_NONBLOCK); fcntl(fd, F_SETFD, FD_CLOEXEC); }

        static const SlirpCb callbacks = [] {
            SlirpCb c = {};
            c.send_packet = [](const void *p, size_t n, void *me) -> slirp_ssize_t {
                ((SlirpNet *)me)->receive_((const uint8_t *)p, n);
                return (slirp_ssize_t)n;
            };
            c.guest_error = [](const char *m, void *) { fprintf(stderr, "net: %s\n", m); };
            c.clock_get_ns = [](void *) { return now(); };
            c.register_poll_socket = c.unregister_poll_socket = [](slirp_os_socket, void *) {};
            c.notify = [](void *me) { ((SlirpNet *)me)->wake(); };
            return c;
        }();
        SlirpConfig config = {};
        config.version = 6;
        config.in_enabled = true;
        inet_aton("10.0.2.0", &config.vnetwork);
        inet_aton("255.255.255.0", &config.vnetmask);
        inet_aton("10.0.2.2", &config.vhost);
        inet_aton("10.0.2.15", &config.vdhcp_start);
        inet_aton("10.0.2.3", &config.vnameserver);
        slirp_ = slirp_new(&config, &callbacks, this);
        if(!slirp_) { fprintf(stderr, "net: libslirp did not start\n"); return; }

        in_addr host, guest;
        inet_aton("127.0.0.1", &host);                       /* never the host's other interfaces */
        inet_aton("10.0.2.15", &guest);
        for(auto &f : forwards)
            if(slirp_add_hostfwd(slirp_, 0, host, f.first, guest, f.second))
                fprintf(stderr, "net: port %d is in use: not forwarded\n", f.first);
        /* libslirp listens with a backlog of 1: macOS resets the second of two connections that arrive together */
        uint32_t t = 0;
        slirp_pollfds_fill_socket(slirp_, &t, [](slirp_os_socket fd, int, void *) { listen(fd, 128); return -1; }, nullptr);
        thread_ = std::thread([this] { run(); });
    }
    ~SlirpNet() override
    {
        {
            std::lock_guard<std::mutex> l(mutex_);
            stop_ = true;
        }
        wake();
        if(thread_.joinable()) thread_.join();
        if(slirp_) slirp_cleanup(slirp_);
        close(wake_[0]);
        close(wake_[1]);
    }
    void send(const uint8_t *frame, size_t size) override
    {
        {
            std::lock_guard<std::mutex> l(mutex_);
            if(out_.size() >= 256) return;                   /* TCP sends it again */
            out_.emplace_back(frame, frame + size);
        }
        wake();
    }

private:
    std::function<void(const uint8_t *, size_t)> receive_;
    Slirp *slirp_ = nullptr;
    std::mutex mutex_;                                       /* out_, stop_ */
    std::vector<std::vector<uint8_t>> out_;
    bool stop_ = false;
    int wake_[2];
    std::thread thread_;

    static int64_t now()
    {
        return std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();
    }
    void wake() { if(write(wake_[1], "", 1) < 0) {} }        /* full: it is awake already */

    void run()
    {
        std::vector<pollfd> fds;
        for(;;)
        {
            std::vector<std::vector<uint8_t>> frames;
            {
                std::lock_guard<std::mutex> l(mutex_);
                if(stop_) return;
                frames.swap(out_);
            }
            for(auto &f : frames) slirp_input(slirp_, f.data(), (int)f.size());

            fds.assign(1, { wake_[0], POLLIN, 0 });
            uint32_t timeout = 1000;
            slirp_pollfds_fill_socket(slirp_, &timeout, [](slirp_os_socket fd, int ev, void *p) {
                auto *v = (std::vector<pollfd> *)p;
                short e = 0;
                if(ev & SLIRP_POLL_IN) e |= POLLIN;
                if(ev & SLIRP_POLL_OUT) e |= POLLOUT;
                if(ev & SLIRP_POLL_PRI) e |= POLLPRI;
                v->push_back({ fd, e, 0 });
                return (int)v->size() - 1;
            }, &fds);
            int r = poll(fds.data(), (nfds_t)fds.size(), (int)timeout);
            bool failed = r < 0 && errno != EINTR;
            if(fds[0].revents) { char b[256]; while(read(wake_[0], b, sizeof b) > 0) {} }
            slirp_pollfds_poll(slirp_, failed, [](int i, void *p) {
                short e = (*(std::vector<pollfd> *)p)[i].revents;
                return (e & POLLIN ? SLIRP_POLL_IN : 0) | (e & POLLOUT ? SLIRP_POLL_OUT : 0) | (e & POLLPRI ? SLIRP_POLL_PRI : 0) |
                       (e & POLLERR ? SLIRP_POLL_ERR : 0) | (e & POLLHUP ? SLIRP_POLL_HUP : 0);
            }, &fds);
        }
    }
};

}  // namespace

std::unique_ptr<Net> Net::create(std::function<void(const uint8_t *, size_t)> receive, const std::vector<std::pair<int, int>> &forwards)
{
    return std::make_unique<SlirpNet>(std::move(receive), forwards);
}

}  // namespace q800
#endif
