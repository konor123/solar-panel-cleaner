# SOLARIX LAN Android 앱 (v3.0.1)

`dashboard/` 웹 앱(`index.html`, `ui.css`, `ui.js`)을 Android `WebView`와 앱 내장 루프백 브리지(`127.0.0.1:<port>`)로 패키징한 독립 실행형 현장 관제 APK 프로젝트입니다. PC 대시보드 서버 없이 휴대폰만으로 로봇 내부망 API(`:8091` 제어/텔레메트리/미리보기, `:8090` 보조 카메라)에 직접 연결합니다.

## 주요 구성

- **웹 자산 단일 원본**: 빌드 시 `syncDashboardAssets` 태스크가 `../dashboard/{index.html,ui.css,ui.js}`를 자동 복사합니다. 중복 웹 소스를 두지 않으며 `company-ci.png`와 서버 Python 스크립트는 포함하지 않습니다.
- **내장 루프백 브리지 (`LocalDashboardServer`)**: 앱 기동 시 `127.0.0.1:0`에 바인딩하고 실행별 난수 `Bearer` 토큰, `Host`, `Origin`, `X-Solar` 헤더, `Content-Security-Policy`를 검증합니다.
- **Wi-Fi 우선 라우팅 (`WifiNetworkProvider`)**: 인터넷이 연결되지 않은 로봇 내부망 Wi-Fi 환경에서도 셀룰러로 우회하지 않도록 `Network.openConnection`으로 요청을 전송합니다.
- **주소 설정 및 기존 앱 호환**:
  - 패키지명 `com.solarix.lanapp`, `versionCode 5`, `versionName 3.0.1`, 표시 이름 `SOLARIX LAN`
  - `com.solarix.remote.MainActivity` `<activity-alias>`로 기존 런처 바로가기 호환
  - 기존 `lan_host.txt` 저장 주소를 `SharedPreferences`로 자동 이관하며 내부망 `/24` 병렬 자동 검색 지원

## 빌드 및 테스트

필수 환경: JDK 17, Android SDK (`platforms;android-36`, `build-tools;36.0.0`)

```bash
cd android
export JAVA_HOME=/usr/lib/jvm/java-17-openjdk-amd64
export ANDROID_HOME=/path/to/android-sdk
./gradlew testReleaseUnitTest assembleRelease --no-daemon
```

출력 파일: `android/app/build/outputs/apk/release/app-release-unsigned.apk`

## 서명 및 검증

릴리스 서명 키(`*.p12`, `*.keystore`, `*.jks`, `*.pass`)는 저장소에 포함하지 않습니다. 기존 `SOLARIX LAN` 배포본 위에 업데이트 설치하려면 동일한 서명 키로 `zipalign` 및 `apksigner` 서명을 수행합니다.

```bash
zipalign -P 16 -f 4 app-release-unsigned.apk aligned.apk
java -jar apksigner.jar sign --ks <keystore.p12> --ks-pass file:<passfile> \
  --v2-signing-enabled true --v3-signing-enabled true --v4-signing-enabled false \
  --out SOLARIX-LAN-3.0.1.apk aligned.apk
java -jar apksigner.jar verify --verbose --print-certs SOLARIX-LAN-3.0.1.apk
zipalign -c -P 16 4 SOLARIX-LAN-3.0.1.apk
```
