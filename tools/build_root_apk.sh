#!/usr/bin/env bash
# 编译个人调试版 Max_robot_root.apk（放开速度限制 + 支持开环 u∈[-1,1] 直控，可与正式版 Max_robot 并存安装）
set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
SDK_DIR="$REPO_ROOT/.android_flutter_sdk"
APP_DIR="$REPO_ROOT/max_robot_root"

if [ ! -x "$SDK_DIR/flutter_dist/flutter/bin/flutter" ]; then
  echo "[错误] 未找到 $SDK_DIR/flutter_dist/flutter/bin/flutter，请先运行一次 bash tools/build_apk.sh 初始化 SDK。" >&2
  exit 1
fi

export FLUTTER_STORAGE_BASE_URL="https://storage.flutter-io.cn"
export PUB_HOSTED_URL="https://pub.flutter-io.cn"
export HOME="$SDK_DIR/build_home"
export PUB_CACHE="$SDK_DIR/pub_cache"
mkdir -p "$HOME" "$PUB_CACHE"
export JAVA_HOME="$SDK_DIR/jdk21"
export ANDROID_HOME="$SDK_DIR/android-sdk"
export ANDROID_SDK_ROOT="$SDK_DIR/android-sdk"
export PATH="$SDK_DIR/flutter_dist/flutter/bin:$JAVA_HOME/bin:$ANDROID_HOME/cmdline-tools/latest/bin:$ANDROID_HOME/platform-tools:/usr/bin:/bin"
export FLUTTER_SUPPRESS_ANALYTICS=true
export GRADLE_USER_HOME="$SDK_DIR/gradle_home"
rm -f "$GRADLE_USER_HOME/init.gradle"

echo "=== 运行 max_robot_root Flutter 单测并编译 Release APK ==="
cd "$APP_DIR"
BUILD_ID="$(date +%Y%m%d_%H%M%S)"
BUILD_NAME="1.0.${BUILD_ID}-root"
BUILD_NUM="$(( $(date +%s) / 10 ))"
flutter pub get
flutter test
flutter build apk --release \
  --build-name="$BUILD_NAME" \
  --build-number="$BUILD_NUM" \
  --dart-define="APP_BUILD_ID=$BUILD_ID"

cp -f "$APP_DIR/build/app/outputs/flutter-apk/app-release.apk" "$REPO_ROOT/Max_robot_root.apk"
printf '%s\n' "$BUILD_ID" > "$REPO_ROOT/Max_robot_root.apk.version"
ls -lh "$REPO_ROOT/Max_robot_root.apk" "$REPO_ROOT/Max_robot_root.apk.version"
echo "=== APK 构建成功 (applicationId=com.maxrobot.max_robot_root): $REPO_ROOT/Max_robot_root.apk ==="
