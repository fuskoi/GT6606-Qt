#!/bin/sh
# Run xunhuan GT6606 Qt app with vendor Qt 5.8 env
ROOT="$(cd "$(dirname "$0")" && pwd)"
cd "$ROOT" || exit 1

if [ -n "$1" ] && [ -x "$1" ]; then
  APP="$1"
  shift
elif [ -x "$ROOT/xunhuan_gt6606" ]; then
  APP="$ROOT/xunhuan_gt6606"
else
  APP="./xunhuan_gt6606"
fi

QTDIR=/usr/local/htnice/Qt-5.8.0
export QT_QPA_PLATFORM_PLUGIN_PATH=$QTDIR/plugins/
export QML2_IMPORT_PATH=$QTDIR/qml/
export LD_LIBRARY_PATH=$QTDIR/lib:$LD_LIBRARY_PATH

if [ -z "$QT_QPA_PLATFORM" ]; then
  export QT_QPA_PLATFORM=linuxfb
fi
export QT_QPA_FB_FORCE_FULLSCREEN="${QT_QPA_FB_FORCE_FULLSCREEN:-1}"

echo "Qt: $QTDIR"
echo "Platform: $QT_QPA_PLATFORM"
echo "App: $APP"
"$APP" "$@"
ret=$?
if [ -w /dev/buzzer ]; then
  printf '0' > /dev/buzzer 2>/dev/null || true
fi
if [ -w /dev/fb0 ]; then
  dd if=/dev/zero of=/dev/fb0 bs=1024 count=4096 >/dev/null 2>&1 || true
fi
exit $ret
