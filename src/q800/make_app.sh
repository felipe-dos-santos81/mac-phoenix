#!/bin/zsh
# make_app.sh ROM RAW-DISK PRAM ICNS APP [APPS-DISK [WINWORLD-DISK]]: builds and packages the self-contained application.
# make_app.sh APP: builds again with the ROM, disks, PRAM and icon that APP already has.
set -e
setopt pipefail
here=${0:A:h}; root=$here/../..
typeset -A disks; names=(AUX3.img Apps.img WinWorld.img)   # by SCSI ID, from 1; main.mm gets them from Info.plist
if (( $# == 1 )); then
  app=${1:A} r=${1:A}/Contents/Resources
  rom=$r/f1acad13.rom pram=$r/pram.img icon=$r/AUX-311.icns
  for name in $names; do [[ ! -f $r/$name ]] || disks[$name]=$r/$name; done
else
  rom=${1:A} pram=${3:A} icon=${4:A} app=${5:A}
  disks=(AUX3.img $2 Apps.img "$6" WinWorld.img "$7")
fi
for f in $rom $pram $icon $disks[AUX3.img]; do [[ -f $f ]] || { print -u2 "make_app.sh: no file $f"; exit 1 }; done
put() { [[ $1 -ef $2 ]] || cp -c $1 $2 }   # a file the application already has stays
cmake -S $here -B $root/build-q800 -G Ninja -DCMAKE_C_COMPILER=/usr/bin/clang -DCMAKE_CXX_COMPILER=/usr/bin/clang++ \
  -DCMAKE_OBJCXX_COMPILER=/usr/bin/clang++ >/dev/null
cmake --build $root/build-q800 -j4 | tail -1
res=$app/Contents/Resources
mkdir -p $app/Contents/MacOS $res/source
cp $root/build-q800/mac-phoenix-q800 $app/Contents/MacOS/AUX-311
strip -x $app/Contents/MacOS/AUX-311
put $rom $res/f1acad13.rom
plist=
for name in $names; do
  if [[ -z $disks[$name] ]]; then rm -f $res/$name; else put $disks[$name] $res/$name; plist+="<string>$name</string>"; fi
done
put $pram $res/pram.img
put $icon $res/AUX-311.icns
cp $here/aux-ftp $res/
# GPL: the changes, and where the rest comes from.
cp $root/LICENSE* $root/LICENSING.md $res/source/
base=$(git -C $root merge-base HEAD origin/main)
index=$(mktemp); cp $(cd $root; git rev-parse --path-format=absolute --git-path index) $index   # new files too; the real index stays as it is
(cd $root; export GIT_INDEX_FILE=$index; git add -u; git add src/q800 tests; git diff --cached --binary $base) > $res/source/mac-phoenix-q800.patch
rm $index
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
<key>Q800Disks</key><array>$plist</array>
<key>LSMinimumSystemVersion</key><string>$minos</string>
<key>LSArchitecturePriority</key><array><string>arm64</string></array>
<key>NSHighResolutionCapable</key><true/>
</dict></plist>
P
codesign --force -s - $app
codesign --verify --strict $app && echo "signed: $app"
