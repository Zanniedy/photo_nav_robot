#!/usr/bin/env bash
set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
SDK_DIR="$REPO_ROOT/.android_flutter_sdk"
APP_DIR="$REPO_ROOT/mobile_app"

mkdir -p \
  "$SDK_DIR/dl_jdk" \
  "$SDK_DIR/dl_cmdline" \
  "$SDK_DIR/dl_flutter" \
  "$SDK_DIR/jdk21" \
  "$SDK_DIR/android-sdk/cmdline-tools" \
  "$SDK_DIR/flutter_dist"

if [ ! -x "$SDK_DIR/jdk21/bin/java" ]; then
  echo "=== [1/5] 下载 OpenJDK 21 ==="
  curl -fL --retry 3 -o "$SDK_DIR/dl_jdk/jdk21.tar.gz" \
    "https://api.adoptium.net/v3/binary/latest/21/ga/linux/x64/jdk/hotspot/normal/eclipse"
  tar -xzf "$SDK_DIR/dl_jdk/jdk21.tar.gz" -C "$SDK_DIR/jdk21" --strip-components=1
fi

if [ ! -x "$SDK_DIR/android-sdk/cmdline-tools/latest/bin/sdkmanager" ]; then
  echo "=== [2/5] 下载 Android SDK Command-line Tools ==="
  curl -fL --retry 3 -o "$SDK_DIR/dl_cmdline/cmdtools.zip" \
    "https://dl.google.com/android/repository/commandlinetools-linux-11076708_latest.zip"
  rm -rf "$SDK_DIR/android-sdk/cmdline-tools/latest" "$SDK_DIR/android-sdk/cmdline-tools/cmdline-tools"
  unzip -q "$SDK_DIR/dl_cmdline/cmdtools.zip" -d "$SDK_DIR/android-sdk/cmdline-tools"
  mv "$SDK_DIR/android-sdk/cmdline-tools/cmdline-tools" "$SDK_DIR/android-sdk/cmdline-tools/latest"
fi

export FLUTTER_STORAGE_BASE_URL="https://storage.flutter-io.cn"
export PUB_HOSTED_URL="https://pub.flutter-io.cn"

if [ ! -x "$SDK_DIR/flutter_dist/flutter/bin/flutter" ]; then
  echo "=== [3/5] 下载 Flutter Stable SDK (官方国内镜像加速) ==="
  FLUTTER_URL="$(/usr/bin/python3 -I -c '
import json, urllib.request
data = json.loads(urllib.request.urlopen("https://storage.flutter-io.cn/flutter_infra_release/releases/releases_linux.json", timeout=20).read().decode())
h = data["current_release"]["stable"]
rel = next(r for r in data["releases"] if r["hash"] == h)
print("https://storage.flutter-io.cn/flutter_infra_release/releases/" + rel["archive"])
')"
  curl -fL --retry 3 -o "$SDK_DIR/dl_flutter/flutter.tar.xz" "$FLUTTER_URL"
  tar -xJf "$SDK_DIR/dl_flutter/flutter.tar.xz" -C "$SDK_DIR/flutter_dist"
fi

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

git config --global --add safe.directory "$SDK_DIR/flutter_dist/flutter" || true
flutter config --no-analytics --android-sdk "$ANDROID_HOME"

if [ ! -d "$ANDROID_HOME/platforms/android-35" ]; then
  echo "=== [4/5] 接受 Android SDK 许可并安装基础构建组件 ==="
  yes | sdkmanager --licenses >/dev/null || true
  sdkmanager "platform-tools" "platforms;android-35" "build-tools;35.0.0" >/dev/null
fi

# 用当前 Flutter 版本生成匹配的 Android Gradle wrapper 与工程骨架，再写入 Max_robot 清单和图标
if [ ! -x "$APP_DIR/android/gradlew" ]; then
  TMP_TPL="$SDK_DIR/tpl_proj"
  rm -rf "$TMP_TPL"
  mkdir -p "$TMP_TPL"
  flutter create --platforms=android --org com.maxrobot --project-name max_robot "$TMP_TPL"
  rm -rf "$APP_DIR/android"
  cp -a "$TMP_TPL/android" "$APP_DIR/android"
  rm -rf "$TMP_TPL"

  cat > "$APP_DIR/android/app/src/main/AndroidManifest.xml" <<'EOF'
<manifest xmlns:android="http://schemas.android.com/apk/res/android">
    <uses-permission android:name="android.permission.INTERNET" />
    <uses-permission android:name="android.permission.ACCESS_NETWORK_STATE" />

    <application
        android:label="Max_robot"
        android:name="${applicationName}"
        android:icon="@mipmap/ic_launcher"
        android:usesCleartextTraffic="true">
        <activity
            android:name=".MainActivity"
            android:exported="true"
            android:launchMode="singleTop"
            android:theme="@style/LaunchTheme"
            android:configChanges="orientation|keyboardHidden|keyboard|screenSize|smallestScreenSize|locale|layoutDirection|fontScale|screenLayout|density|uiMode"
            android:hardwareAccelerated="true"
            android:windowSoftInputMode="adjustResize">
            <meta-data
                android:name="io.flutter.embedding.android.NormalTheme"
                android:resource="@style/NormalTheme" />
            <intent-filter>
                <action android:name="android.intent.action.MAIN"/>
                <category android:name="android.intent.category.LAUNCHER"/>
            </intent-filter>
        </activity>
        <meta-data
            android:name="flutterEmbedding"
            android:value="2" />
    </application>
</manifest>
EOF

  rm -rf "$APP_DIR/android/app/src/main/res/mipmap-anydpi-v26"
  /usr/bin/python3 "$REPO_ROOT/tools/gen_max_robot_icons.py"
fi

echo "=== [5/5] 运行 Flutter 单元测试并编译 Release APK ==="
cd "$APP_DIR"
BUILD_ID="$(date +%Y%m%d_%H%M%S)"
BUILD_NAME="1.0.${BUILD_ID}"
BUILD_NUM="$(( $(date +%s) / 10 ))"
flutter pub get
flutter test
flutter build apk --release \
  --build-name="$BUILD_NAME" \
  --build-number="$BUILD_NUM" \
  --dart-define="APP_BUILD_ID=$BUILD_ID"

cp -f "$APP_DIR/build/app/outputs/flutter-apk/app-release.apk" "$REPO_ROOT/Max_robot.apk"
printf '%s\n' "$BUILD_ID" > "$REPO_ROOT/Max_robot.apk.version"
ls -lh "$REPO_ROOT/Max_robot.apk" "$REPO_ROOT/Max_robot.apk.version"
echo "=== APK 构建成功 (versionName=$BUILD_NAME versionCode=$BUILD_NUM build=$BUILD_ID): $REPO_ROOT/Max_robot.apk ==="
