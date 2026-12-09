# 스마트모빌리티공학실험1 기말 실행 방법 — 12253428 김솔잎

- 코드: https://github.com/solip0442/roboracer-limo (ws_limo_humble)
- 도커 이미지: solip0442/roboracer-limo:latest (LIMO 1용, 조교 이미지 yspark98/limo1_humble 기반 + Nav2)

## 1. 준비 (경기 30분 전, Wi-Fi 켠 상태)
LIMO PRO (wego)
```
cd ~/Documents && git clone https://github.com/solip0442/roboracer-limo.git
```
LIMO 1 (agilex)
```
cd /home/agilex/Documents && git clone https://github.com/solip0442/roboracer-limo.git
sudo docker pull solip0442/roboracer-limo:latest
```
조교 지도(pgm, yaml) → `ws_limo_humble/maps/`에 넣고 `ws_limo_humble/config.sh`의 `MAP=` 수정 → **Wi-Fi 끄기**

## 2. 실행
```
cd ~/Documents/roboracer-limo/ws_limo_humble     # LIMO 1은 ./limo1.sh 로 컨테이너에 먼저 들어감
./up.sh                 # 센서·드라이버·위치추정·컨트롤러 자동 실행 (control_mode=1 확인)
rviz2 -d my.rviz &      # 2D Pose Estimate로 출발 위치 지정
./race.sh               # 경로 계산 후 "Enter를 누르면 출발" 표시
```
→ 출발 신호에 **Enter** (이후 키보드·마우스 사용 없음, 비상 정지는 조이스틱 레버)

## 3. 동작
- 지도 기반 위치추정(AMCL) → A* + Elastic Band 글로벌 경로 → 라이다 장애물 감지 시 A* + E-Band 로컬 경로 → Regulated Pure Pursuit 추종
- 6바퀴 연속 주행, E-stop 등으로 주행이 끊기면 1초 뒤 자동 재개
- 종료: `./down.sh`  /  상태 확인: `./check.sh`
