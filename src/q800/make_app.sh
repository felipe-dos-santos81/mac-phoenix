#!/bin/zsh
# make_app.sh ROM RAW-DISK PRAM ICNS APP [APPS-DISK]: builds and packages the self-contained application.
set -e
here=${0:A:h}; root=$here/../..
rom=${1:A} disk=${2:A} pram=${3:A} icon=${4:A} app=${5:A}
cmake -S $here -B $root/build-q800 -G Ninja -DCMAKE_C_COMPILER=/usr/bin/clang -DCMAKE_CXX_COMPILER=/usr/bin/clang++ \
  -DCMAKE_OBJCXX_COMPILER=/usr/bin/clang++ >/dev/null
cmake --build $root/build-q800 -j4 | tail -1
res=$app/Contents/Resources
mkdir -p $app/Contents/MacOS $res/source
cp $root/build-q800/mac-phoenix-q800 $app/Contents/MacOS/AUX-311
strip -x $app/Contents/MacOS/AUX-311
cp $rom $res/f1acad13.rom
rm -f $res/AUX3.img $res/Apps.img
cp -c $disk $res/AUX3.img
[[ -z $6 ]] || cp -c $6 $res/Apps.img
cp $pram $res/pram.img
cp $icon $res/AUX-311.icns
cp $here/aux-ftp $res/
# GPL: the changes, and where the rest comes from.
cp $root/COPYING $res/source/ 2>/dev/null || cp $root/LICENSE* $res/source/
base=$(git -C $root merge-base HEAD origin/main)
(cd $root; git add -N src/q800; git diff $base) > $res/source/mac-phoenix-q800.patch
print "AUX-311 is mac-phoenix, GPL-2.0-or-later, with the attached patch.
https://github.com/sirmick/mac-phoenix at commit $base
Needs: brew install libslirp (BSD license; linked in, with GLib, LGPL-2.1, gettext's libintl, LGPL-2.1, and PCRE2, BSD)
Build: git apply mac-phoenix-q800.patch; cmake -S src/q800 -B build-q800 -G Ninja; cmake --build build-q800" > $res/source/README
minos=$(otool -l $app/Contents/MacOS/AUX-311 | awk '/minos/{print $2; exit}')   # what Homebrew's libraries allow
cat > $app/Contents/Info.plist <<P
<?xml version="1.0" encoding="UTF-8"?>
<!DOCTYPE plist PUBLIC "-//Apple//DTD PLIST 1.0//EN" "http://www.apple.com/DTDs/PropertyList-1.0.dtd">
<plist version="1.0"><dict>
<key>CFBundleExecutable</key><string>AUX-311</string>
<key>CFBundleIdentifier</key><string>local.mac-phoenix.aux-311</string>
<key>CFBundleName</key><string>A/UX 3.1.1</string>
<key>CFBundleDisplayName</key><string>AUX-311</string>
<key>CFBundleIconFile</key><string>AUX-311</string>
<key>CFBundlePackageType</key><string>APPL</string>
<key>CFBundleShortVersionString</key><string>3.1.1</string>
<key>CFBundleVersion</key><string>1</string>
<key>LSMinimumSystemVersion</key><string>$minos</string>
<key>LSArchitecturePriority</key><array><string>arm64</string></array>
<key>NSHighResolutionCapable</key><true/>
</dict></plist>
P
codesign --force -s - $app
codesign --verify --strict $app && echo "signed: $app"
