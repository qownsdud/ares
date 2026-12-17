# ARES 실험 · 트러블슈팅 전체 정리

> 작성 2026-12-17. 팀원 전달용 · 완료 보고서 근거 자료. 각 기능을 **왜 이렇게 골랐는지** 실험 수치와 영상으로 설명합니다.

## 읽는 법
- 숫자는 원래 기록 (실험 README, 로그 csv · json, 커밋 메시지, 이슈 댓글) 에서 그대로 옮겼습니다. 기록끼리 값이 다르면 **(기록마다 다름: A — 출처1 / B — 출처2)** 로 둘 다 적었습니다.
- 원래 기록에 없고 이 정리에서 판단한 것은 **추정**, 로그에서 직접 계산한 것은 **(이 정리에서 계산)** 으로 표시했습니다.
- 경로
  - `~/ares_logs/...`, `~/ares_media/...` : 이 정리를 만든 PC (PC A) 의 로그 · 영상. 저장소에 없습니다.
  - 영상 사본은 팀 저장소 Release (`docs-videos-*`, 14장) 에 있습니다. 원본 경로는 PC A 기준.
  - `int4/...` : 저장소 경로. **실험 README 상당수가 이 브랜치 (version3 기준) 에 없습니다.** 카드에 브랜치를 함께 적었습니다 (E15~E29: `feature/int4-bench`, E20: 태그 `int4-nav2explore-1213`, E34 · E35: `personal/backup/20261215/...`, E41 · E43 · E44 · E45: `origin/feature/dwa-lowcost`).
  - README 의 그림 · 영상 링크 상당수는 개인 저장소 GitHub Release (`int4-slam-20261213`, `int4-night2-20261213`, `night-20261215`, `policy-20261214`, `perception-20261215`) 에 있습니다.
- 브랜치 약칭: **v3** = `origin/version3`, **main** = `origin/main`, **lowcost** = `origin/feature/dwa-lowcost` (12/17 푸시, `052f745e`), **thermal** = `feature/thermal` (푸시 전).
- odom 은 모든 실험에서 시뮬레이터 정답값입니다. SLAM 위치 오차는 실제 로봇 성능이 아닙니다.
- 진행 중인 실험 E42 는 12/17 11시쯤 파일 상태만 적었습니다. E45 는 12/17 README (lowcost `052f745e`) 로 갱신했습니다.

## 목차

- [한눈에: 기능별 실험 수](#한눈에-기능별-실험-수)
- [1. SLAM · 라이다](#1-slam--라이다)
- [2. 탐색 (SCOPE) · 사람 놓침](#2-탐색-scope--사람-놓침)
- [3. 경로 · DWA · Nav2](#3-경로--dwa--nav2)
- [4. 장애물 · 딛기 판단 (의자 · 선반 · 문틀)](#4-장애물--딛기-판단-의자--선반--문틀)
- [5. 걷기 · 자세 (stand-mode)](#5-걷기--자세-stand-mode)
- [6. YOLO · 사람 위치](#6-yolo--사람-위치)
- [7. 열화상](#7-열화상)
- [8. 두 PC · 웹 · 실행](#8-두-pc--웹--실행)
- [9. RTF](#9-rtf)
- [10. 트러블슈팅](#10-트러블슈팅)
- [11. 현재 시연 기본값과 근거](#11-현재-시연-기본값과-근거)
- [12. 남은 문제와 시연 뒤 할 일](#12-남은-문제와-시연-뒤-할-일)
- [13. 빠진 기록](#13-빠진-기록)
- [14. 전체 영상 목록](#14-전체-영상-목록)

## 한눈에: 기능별 실험 수

| 기능 | 실험 수 | 실험 |
|---|---|---|
| 1. SLAM · 라이다 | 13 | E00, E01, E02, E03, E04, E05, E06, E07, E08, E10, E12, E13, E14 |
| 2. 탐색 (SCOPE) · 사람 놓침 | 7 | E15, E17, E25, E26, E27, E30, E35 |
| 3. 경로 · DWA · Nav2 | 7 | E20, E24, E36, E40, E44, E45, 12/16 Nav2 귀환 실패 |
| 4. 장애물 · 딛기 판단 (의자 · 선반 · 문틀) | 5 | E38, E39, E41, E43, 12/16 의자 영상 |
| 5. 걷기 · 자세 (stand-mode) | 3 | E34, 12/11 걸음 설정 (gait), 12/16 stand-mode |
| 6. YOLO · 사람 위치 | 6 | E16, E22, E28, E29, E37, E37 후속 (12/16) |
| 7. 열화상 | 2 | 12/16 열화상 비교, 12/16 WispyFire 병원 렌더 |
| 8. 두 PC · 웹 · 실행 | 5 | E18, E19, E21, E23, 12/16 두 PC 실행 |
| 9. RTF | 3 | E09, E11, E42 |

번호 없는 12/11 · 12/16 기록도 한 칸씩 세었습니다. E31 · E32 · E33 은 어디에도 자료가 없습니다 (13장).

## 1. SLAM · 라이다

> 🎬 영상: [`docs-videos-slam`](https://github.com/qownsdud/ares/releases/tag/docs-videos-slam) (9개) · 대표 영상: [`docs-videos-highlights`](https://github.com/qownsdud/ares/releases/tag/docs-videos-highlights)

**왜 이렇게 골랐나 (요약)**
- SLAM 위치가 4 m 넘게 틀린 원인을 입력부터 좁혀 갔다 (E01~E06): 안 맞은 빔을 12.5 m 로 내보내 가짜 벽이 생김 (E04), 벽 하나뿐인 복도 (E05), RTX 라이다 한 바퀴에서 72° 조각이 통째로 빠짐 (E06).
- 설정만 바꿔서는 나아지지 않아 (E03 폐기) **SLAM 전용 광선 라이다 + NaN + odom 신뢰 설정** 으로 위치 오차 4.0 → 0.03 m (E07 채택). slam_toolbox 를 RTAB-Map 대신 고름 (E08).
- robot1 탐색 라이다도 광선으로 (E13 채택), 범위 이탈 · 깊이 가짜 벽 정리 (E12), `--slam on` 전체 임무 확인 (E14).

### E00 · 지도 비교: 매퍼 지도 vs SLAM 지도

- 날짜: 2026-12-13 (커밋 12-13 15:11)
- 목적: 깊이 카메라 매퍼 지도와 slam_toolbox 지도의 벽이 얼마나 같은지.
- 바꾼 것: 없음 (비교만). SLAM 쪽은 E02 (스캔 맞추기 끔) 지도 → 위치 오차 0, 그리는 방식만 비교.
- 설정: shadow1 기록 재생, `use_scan_matching=false`.
- 핵심 수치:

| 항목 | 값 |
|---|---|
| 벽 셀 IoU (같은 칸만) | 0.13 |
| SLAM 벽 중 매퍼 벽에서 10 cm 안 | 99.9% |
| 매퍼 벽 중 SLAM 벽에서 10 cm 안 | 32% |

- (기록마다 다름: IoU 0.13, 10 cm 안 99.9% — E00 README (E02 재생 지도) / IoU 0.12~0.18, 10 cm 안 84~98% — int4/SLAM_LOG.md (shadow2·on1·shadow3 실주행 지도로 추정). 대상 지도가 다르다.)
- 결론: **참고(채택 근거)**. SLAM 벽은 거의 맞고, IoU 가 낮은 건 매퍼에만 있는 낮은 잔해 · 두꺼운 벽 때문. → SLAM 지도만으로는 낮은 잔해를 못 보니 깊이 장애물을 합쳐야 한다 (뒤의 `/map_fused`, E14).
- 그림·영상: Release `E00_maps.png`, `E00_diff.png` (로컬 없음). 로컬 원자료: `~/ares_logs/int4slam/shadow1/mapper.npz`, `~/ares_logs/int4slam/shadow1/cmp.png`
- 커밋: `1dba7e75` docs(int4): SLAM 1단계 결과와 실험 기록 E01~E07 · `c25e2ff8` feat(int4): SLAM 측정 도구, RTAB-Map 비교 래퍼…
- 출처: int4/slam_records/E00_map_compare/README.md, int4/SLAM_LOG.md

---

### E01 · shadow1: 임무는 정상, SLAM 위치는 크게 틀림

- 날짜: 2026-12-13 (shadow1 폴더 13:43)
- 목적: slam_toolbox 를 옆에서 돌리는 그림자 모드로 전체 시나리오에서 위치 정확도 측정.
- 바꾼 것: slam_toolbox 그림자 모드 추가 (탐색에는 아무것도 안 줌), 센서 기록(bag).
- 설정: `run.py --stack full --slam shadow`, 사람 (0,0.8)(5.5,3.2)(-4,-0.5), `--lidar2 ray`.
- 핵심 수치:

| 항목 | 값 | 기준 |
|---|---|---|
| 임무 | 3명 발견 · 지원 완료, 356초, 넘어짐 0 | - |
| 위치 오차 평균 / 최대 | 4.023 / 11.453 m | 평균 0.15 m 이하 |
| 방향 오차 평균 / 최대 | 25.1 / 48.64 도 | - |
| RTF (걷는 동안) | 약 0.70 | 0.75 이상 |

- (기록마다 다름: RTF 약 0.70 — E01 README / 평균 0.72 · 최저 0.67 — E07 README 표, SLAM_LOG)
- 결론: **문제 발견**. 기존 시스템엔 영향 없음, SLAM 은 첫 걸음부터 뒤로 끌림 → E02 에서 입력 확인.
- 그림·영상: Release `E01_path_overlay.png`, `E01_error_time.png` (로컬 없음). 로컬: `~/ares_logs/int4slam/shadow1/` (bag, pose.csv, slam.npz, web_end.png, cmp.png). 영상 없음.
- 커밋: `12421122` feat(int4): slam_toolbox 그림자 모드 (--slam shadow) · `1dba7e75`
- 출처: E01_shadow1/README.md, SLAM_LOG.md

---

### E02 · 스캔 맞추기를 끄면 오차 0

- 날짜: 2026-12-13
- 목적: TF · 입력 경로가 틀렸는지 가르기.
- 바꾼 것: `use_scan_matching=false` 로 같은 기록 재생.
- 설정: `bin/replay.sh <이름> shadow1/bag 4 <도메인> 키=값` (시뮬 없이 4배속 재생).
- 핵심 수치:

| 항목 | 켬 (E01) | 끔 |
|---|---|---|
| 위치 오차 평균 [m] | 4.02 | 0.0 |
| 방향 오차 평균 [도] | 25.1 | 0.0 |

- 결론: **원인 좁힘**. TF · 입력은 정상, 문제는 스캔 맞추기 안. 오차 0 은 정답 odom 을 그대로 쓴 값.
- 그림·영상: Release `E02_error_time.png` (로컬 없음). 로컬: `~/ares_logs/int4slam/replay/nomatch/` (추정: 이 재생), `~/ares_logs/int4slam/replay/`
- 커밋: `1dba7e75`, `c25e2ff8`
- 출처: E02_match_off/README.md

---

### E03 · 설정값 비교: 설정만으로는 낫지 않음

- 날짜: 2026-12-13 (replay 폴더 14:05)
- 목적: slam_toolbox 설정 누락/기본값 문제인지 확인.
- 바꾼 것: 공식 설정(`official`) + 값 몇 개씩 변경 23가지. dv/av/min = odom 신뢰, smear = 벽 번짐 폭, link = 옛 스캔 잇기 기준, noloop = 루프 닫기 끔, `x_` = 스캔 모양 변경 (n4 빔 1/4, infnan 안 맞은 빔 inf), `rawscan` 원본 라이다.
- 설정: `bin/replay.sh … 키=값` (4배속 재생).
- 핵심 수치 (발췌, 전체 23행은 README):

| 실험 | 위치 평균 [m] | 위치 최대 [m] | 방향 평균 [도] | 방향 최대 [도] |
|---|---|---|---|---|
| base | 6.538 | 11.51 | 10.86 | 41.38 |
| official | 4.908 | 10.606 | 18.68 | 57.12 |
| dv0.1_min0.1 (최저) | 2.488 | 4.535 | 17.39 | 25.07 |
| dv0.1_av0.35 | 3.518 | 5.83 | 21.68 | 35.19 |
| x_infnan | 4.354 | 5.894 | 7.15 | 14.16 |
| rawscan | 14.127 | 18.014 | 26.13 | 178.03 |

- 결론: **폐기 (설정만 바꾸기)**. 최선도 2.5 m. 같은 설정 재생도 값이 흔들림 (E01 4.0 m, 재생 6.5 m) → 스캔 값 자체 조사 (E04).
- 그림·영상: Release `E03_params_bar.png` (로컬 없음). 로컬: `~/ares_logs/int4slam/replay/<설정이름>/` (eval.txt, pose.csv, p.yaml)
- 커밋: `1dba7e75`
- 출처: E03_params/README.md

---

### E04 · "안 맞은 빔 = 12.5 m" 가 가짜 벽이 됨

- 날짜: 2026-12-13 (kt 폴더 14:27)
- 목적: 스캔 맞추기가 걸음마다 뒤로 밀리는 원인.
- 바꾼 것: 안 맞은 빔 · 지운 빔을 12.5 m → **NaN** (inf 는 뒤 점까지 버려 못 씀). 이어서 NaN + odom 더 믿기 조합.
- 설정: SLAM 계산 부분만 따로 불러 걸음별 맞추기 (`~/ares_logs/int4slam/kt/`, 추정), 전체 재생은 E03 과 같은 replay.
- 핵심 수치:

| | 바꾸기 전 | 바꾼 뒤 |
|---|---|---|
| 한 번 맞출 때 오차 (중앙값) | 0.26 m (찾는 범위 ±0.25 m 끝) | 0.02 m |
| 0.1 m 넘게 틀린 횟수 | 대부분 | 33 / 407 |

| 전체 재생 | 위치 평균 [m] | 위치 최대 [m] | 방향 평균 [도] | 방향 최대 [도] |
|---|---|---|---|---|
| nan | 4.4 | 5.802 | 5.42 | 13.2 |
| n_dv.05_av | 0.924 | 1.52 | 4.8 | 11.5 |
| n_dv.1_av_s.05 (최저) | 0.909 | 1.469 | 3.92 | 10.8 |
| n_dv.2 | 1.705 | 2.59 | 5.48 | 13.4 |

- 원인 (README): 스캔 맞추기는 최대 거리 밖 점도 버리지 않음 → 반지름 12.5 m 원 + 로봇 중심 점(0 m) 이 로봇과 함께 움직여 "안 움직였다" 로 판단.
- 결론: **채택 (NaN)**. 첫 번째 원인 맞음. 남은 0.9 m 는 북쪽 긴 복도 → E05.
- 그림·영상: Release `E04_scan_points.png`, `E04_step_error.png`, `E04_nan_params_bar.png` (로컬 없음). 로컬: `~/ares_logs/int4slam/kt/` (steps.py, scans.bin, all.txt), `~/ares_logs/int4slam/replay/nan/`, `~/ares_logs/int4slam/replay/n_dv.1_av_s.05/`
- 커밋: `1dba7e75`, `dfc56767` feat(int4): robot1 SLAM 용 광선 라이다와 수평 프레임, robot2 광선은 5프레임에 나눠 쏨
- 출처: E04_missed_beams/README.md, SLAM_LOG.md "문제와 고친 방법 1", int4/config/slam_int4.yaml 주석

---

### E05 · 벽 하나만 보이는 복도에서는 앞뒤를 가릴 수 없음

- 날짜: 2026-12-13
- 목적: E04 뒤 남은 오차 (북쪽 복도 y≈10 m 왕복, 앞뒤 방향) 원인.
- 바꾼 것: 없음 (분석). 정답 자리에서 스캔을 ±0.5 m 밀며 앞선 스캔 10개와 점수 계산.
- 설정: 오프라인 계산.
- 핵심 수치 (최고 점수 = 1):

| 장소 | 정답 자리 | 벽 따라 26 cm 뒤로 | 벽에서 26 cm 떨어지게 |
|---|---|---|---|
| 벽이 여러 방향 (t=300 s) | 0.99 | 0.902 | 0.696 |
| 북쪽 복도 (t=120 s) | 0.95 | **0.962** | 0.178 |

- 결론: **채택 (odom 더 믿는 설정)**. 복도에선 밀린 자리가 정답보다 점수가 높음. 같은 구간에 라이다 조각 빠짐(E06)도 겹쳐 몫은 나누지 않음.
- 그림·영상: Release `E05_score_map.png` (로컬 없음).
- 커밋: `1dba7e75`
- 출처: E05_flat_corridor/README.md, slam_int4.yaml 주석 ("odom 을 더 믿게…")

---

### E06 · 라이다 한 바퀴에서 72도 조각이 통째로 빠짐

- 날짜: 2026-12-13 (slice_base 14:09, slice_wait 14:13)
- 목적: 복도 앞쪽 벽이 "안 맞음" 으로 나오는 원인.
- 바꾼 것: (1) 화면 갱신 기다리기 (2) robot2 광선을 5프레임에 나눠 쏘기.
- 설정: `bin/simonly.sh`, `bin/slice.py`, 시뮬만 · robot1 제자리 회전 약 23초.
- 핵심 수치:

| 조건 (시뮬만) | 조각별 빈 비율 [%] 0~72 / 72~144 / 144~216 / 216~288 / 288~360도 | RTF |
|---|---|---|
| 지난밤 방식 (robot2 광선 360줄 한 프레임) | 0 / 33 / 1 / 1 / 7 | 0.95 |
| 화면 갱신 기다림 | 0 / 0 / 0 / 0 / 0 | **0.58** |
| robot2 광선 5프레임 나눔 | 2 / 3 / 2 / 5 / 1 | 0.92 |
| 같은 설정 다시 | 2 / 4 / 1 / 5 / 2 | 0.94 |

- shadow1 에서 스캔의 92% 가 한 조각 이상 빔.
- **바로잡음 (README)**: 나눠 쏘기 효과 (33 → 3%) 는 시뮬만 켰을 때뿐. 전체 주행 off1 에서도 72~144도 조각 31% 빔.
- 원인 추정 (README): 라이다 10 Hz, 화면 갱신 50번 → 한 바퀴 5조각, 갱신이 밀리면 조각 버림.
- 결론: **"기다리기" 폐기 (RTF 0.58), 나눠 쏘기는 채택했지만 효과 제한적 → SLAM 전용 광선 라이다 (E07)**.
- 그림·영상: Release `E06_slice_empty.png`, `E06_polar_scan.png`, `E06_spread_before_after.png` (로컬 없음). 로컬: `~/ares_logs/int4slam/slice_base/`, `~/ares_logs/int4slam/slice_wait/`, `~/ares_logs/int4slam/slice_n2_s5/` (trace.csv, sim.log)
- 커밋: `dfc56767` (robot2 광선 5프레임 나눔), `1dba7e75`
- 출처: E06_lidar_slices/README.md, SLAM_LOG.md "남은 문제"

---

### E07 · SLAM 전용 광선 라이다: 위치 오차 4.0 → 0.03 m

- 날짜: 2026-12-13 (shadow2 14:32, off1 14:50, on1 14:59, shadow3 18:59 폴더 시각)
- 목적: 빠지지 않는 스캔을 SLAM 에 주면 낫는지.
- 바꾼 것: PhysX 광선 720줄 라이다 (몸 위 0.47 m, 10 Hz, 5프레임 나눔) 를 SLAM 에만 (`/robot1/scan_slam`), 안 맞은 빔 NaN, odom 더 믿기 (`distance_variance_penalty` 0.1 등), `base_flat` 프레임. 탐색 · 매퍼는 원래 라이다 그대로.
- 설정: `run.py --stack full --slam shadow` (shadow2, on1, shadow3), `--slam off` (off1), 같은 사람 배치. sim 에 `--slam-scan`.
- 핵심 수치:

| 실행 | 위치 평균 / 최대 [m] | 방향 평균 / 최대 [도] | RTF 평균 / 최저 |
|---|---|---|---|
| shadow1 | 4.023 / 11.453 | 25.1 / 48.64 | 0.72 / 0.67 |
| shadow2 | 0.027 / 0.088 | 0.06 / 0.6 | 0.66 / 0.62 |
| on1 | 0.04 / 0.125 | 0.11 / 0.72 | 0.67 / 0.63 |
| shadow3 | 0.061 / 0.114 | 0.12 / 0.37 | 0.66 / 0.6 |
| off1 (SLAM 끔) | - | - | 0.71 / 0.66 |

| 실행 | 임무 | 찾은 사람 | 지원 | 시간 [s] |
|---|---|---|---|---|
| shadow2 | 완료 | 3/3 | 3/3 | 327 |
| on1 | 완료 | 3/3 | 3/3 | 295 |
| shadow3 (카메라·화면 녹화) | 완료 | **2/3** | 2/2 | 338 |
| off1 | **시간 초과** | 3/3 | 3/3 | 720 |

- SLAM_LOG 추가값: slam_toolbox CPU 평균 3~5% (코어 하나), 스캔 처리 지연 중앙 0.00 s · 최대 0.04 s (shadow2, on1).
- 결론: **채택 (SLAM 전용 광선 라이다 + NaN + odom 신뢰 설정)**. 스캔과 설정을 같이 바꿔 몫은 안 나눔. SLAM 을 켜면 RTF −0.04~0.05, 꺼도 0.71 이라 0.75 미달 → SLAM_LOG 는 "1B (교체 모드) 는 하지 않았다". 임무 차이(2/3, 시간 초과)는 SLAM 탓 아님 (그림자 모드는 탐색에 영향 없음).
- 그림·영상: Release `E07_before_after.png`, `E07_path_overlay.png`, `E07_error_time.png`, `E07_maps.png`, `E07_diff.png`, `E07_shadow3_isaac_slam_x4.mp4` (로컬 없음). 로컬 영상: `~/ares_logs/int4slam/shadow3/isaac.mp4` (539.12 s, Isaac 화면만). 로컬 지도 프레임: `~/ares_logs/int4slam/shadow3/mapframes/` (264장).
- 커밋: `dfc56767`, `12421122`, `c25e2ff8`, `1dba7e75`
- 출처: E07_slam_lidar/README.md, SLAM_LOG.md, slam_int4.yaml

---

### E08 · slam_toolbox vs 팀원 RTAB-Map (같은 기록)

- 날짜: 2026-12-13 (e08_slam 15:10, e08_rtab 15:30)
- 목적: 위치 오차 · 계산량 · 지도 내용 비교 (카메라 RTAB-Map 이 낮은 잔해를 보나).
- 바꾼 것: SLAM 엔진만. RTAB-Map 설정은 test1 `launch_go2_rtabmap_2d.sh` 그대로 (Reg/Strategy 0, Grid/Sensor 1, Grid/RangeMax 5.5 등), 프레임 · 토픽만 `robot1/...`.
- 설정: shadow3 기록 실제 속도 재생, `bin/e08.sh slam`, `bin/e08.sh rtab`.
- 핵심 수치:

| 항목 | slam_toolbox | RTAB-Map |
|---|---|---|
| 위치 오차 평균 / 최대 [m] | 0.066 / 0.123 | **0.015 / 0.047** |
| 방향 오차 평균 / 최대 [도] | 0.29 / 0.61 | 0.23 / 0.92 |
| 처리 시간 | 결과 지연 최대 0.02 s | 한 장 평균 0.0209 / 최대 0.064 s, 지연 중앙 0.12 s |
| CPU 평균 / 최대 (코어 1 = 100%) | **1.9 / 9.0%** | 7.2 / 24.9% |
| 낮은 잔해 (12~24 cm) 중 10 cm 안에 벽 | 8% | 8% |

- (기록마다 다름: slam_toolbox CPU 평균 1.9% — E08 (재생) / 3~5% — SLAM_LOG (실주행). 지연 최대 0.02 s — E08 / 0.04 s — SLAM_LOG (shadow2, on1). 조건이 다름.)
- RTAB-Map 은 매퍼가 낮은 잔해로 찍은 칸의 66% 를 빈칸으로 봄, 카메라 앞쪽 5.5 m 만 채워 남서쪽 · 벽 일부가 빔.
- 결론: **slam_toolbox 채택, RTAB-Map 보류**. 360도 라이다라 벽이 이어지고 CPU 적음. 낮은 잔해는 어느 쪽이든 매퍼 깊이 층 필요. RTAB-Map 의 작은 오차는 odom 을 거의 그대로 쓴 덕일 수 있음 (오차 섞은 odom 비교 필요).
- 그림·영상: Release `E08_error_compare.png`, `E08_maps.png`, `E08_debris_zoom.png` (로컬 없음). 로컬: `~/ares_logs/int4slam/e08_slam/`, `~/ares_logs/int4slam/e08_rtab/` (rtabmap.db, pose.csv). 영상은 E07 의 shadow3 와 같은 기록.
- 커밋: `0c9571e0` docs(int4): E08, E09 기록과 중단한 E10 일부 결과 추가 · `c25e2ff8` (RTAB-Map 비교 래퍼)
- 출처: E08_rtabmap/README.md, SLAM_LOG.md "다음 단계"

---

### E10 · robot1 라이다를 광선 라이다로 교체 (중단, 일부 결과)

- 날짜: 2026-12-13 (slice_s_ray 16:28, ray8 16:30)
- 목적: 무거운 RTX 렌더를 없애 RTF 를 올리고 빈 조각을 없애기. (매퍼는 '안 맞음' 을 8.5 m 까지 빈 공간으로 칠하므로 빠진 조각 쪽 벽이 빈 공간이 될 수 있음)
- 바꾼 것: `--sim "--lidar1 ray ..."` 옵션 (기본은 원래 라이다).
- 설정: 짧은 시험 2번, 전체 주행은 시뮬 115초쯤 일정 때문에 중단 (ray8).
- 핵심 수치:

| | 원래 (RTX) | 광선 |
|---|---|---|
| 짧은 시험 RTF (SLAM 켬) | 0.90 | 1.00, 1.01 |
| 가장 심한 조각 빈 비율 (짧은 시험) | 23% | 0% |
| 전체 주행 RTF 평균 / 최저 | 0.68 / 0.58 (on2) | 0.73 / 0.64 (115초까지) |
| 전체 주행 가장 심한 조각 빈 비율 | 31~43% | 1% |

- 로그 확인: `e10.out` "s_ray … 빈 조각 비율 [0. 0. 0. 0. 0.]", "t=30 RTF=1.00 … 광선 1.8 ms/프레임".
- 결론: **보류 → E13 에서 채택**. 빈 조각은 없어짐, RTF 조금 오르나 0.75 미달 (115초까지). robot1 이 건물 밖 (-20.5, 4.8) 으로 나감 → 빈 조각만으론 설명 안 됨 (E12 로 이어짐).
- 그림·영상: 없음. 로컬: `~/ares_logs/int4slam/ray8/`, `~/ares_logs/int4slam/slice_s_ray/`, `~/ares_logs/int4slam/e10.out`
- 커밋: `98fadeec` feat(int4): robot1 라이다를 광선 라이다로 바꾸는 옵션 추가 (기본은 그대로) · `0c9571e0`
- 출처: E10_lidar1_ray/README.md, SLAM_LOG.md "2026-12-13 오후 추가"

---

### E12 · 탐색 범위 이탈과 깊이 카메라 가짜 벽 (라이다 · 매퍼 관련 부분)

- 날짜: 2026-12-13 (S2_run1 18:00, live_1639 16:40)
- 목적: 12/13 낮 주행 9번 중 8번에서 robot1 이 범위 (x -11.5~9.0, y -2.2~9.5) 밖으로 0.4 m 넘게 나감 (멀게는 x -20.5), off1/off2/on2 시간 초과 원인.
- 바꾼 것: (1) 플래너: 범위 + 0.4 m 밖 길 막기 (2) `mission_bridge.py`: Nav2 · `/map_web` 도 범위 밖을 벽으로 (3) 매퍼: 깊이 사진 시각의 위치가 올 때까지 0.3 s 기다리고 안 오면 버림 (4) 갇히면 30 s 뒤 끝, 해 본 순찰 지점 재선택 안 함.
- 설정: 배치 (0,0.8)(5.5,3.2)(-4,-0.5), SLAM 그림자, 화면 · 뷰포트 녹화.
- 원인 근거 (숫자):

| 원인 | 근거 |
|---|---|
| `INT4_BOUNDS` 는 목표 고를 때만, A* 엔 남쪽 경계만 | 밖을 막아도 안쪽 갈 수 있는 넓이는 0~6 m² 만 줄어듦 (지난 지도 13장) |
| 매퍼가 깊이 시각의 위치가 없으면 최신 위치를 대신 씀 → 비스듬한 가짜 벽 | shadow3 기록을 정확한 시각으로 쌓으면 높은 장애물 5,418 칸, 0.02초 어긋나면 6,974~8,944 칸 (metrics: +0.021 → 8944, −0.021 → 6974, −0.1 → 12464). off1 의 벽은 라이다 기록만으로 다시 그리면 없음 |
| 갇혀도 '탐색 끝' 안 나옴 | off1, off2 플래너 로그: 8초씩 5분 넘게 같은 자리 |
| 길 없는 순찰 지점 반복 선택 (0.5초마다) | on2 플래너 로그 |

- 핵심 수치:

| | off1 (전) | off2 (전) | S1_on (전, 재부팅 후) | **S2_run1 (후)** |
|---|---|---|---|---|
| 끝 | 시간 초과 720 s | 시간 초과 600 s | 완료 228 s | **완료 178 s** |
| 찾은 / 지원 | 3/3, 3/3 | 2/3, 1/3 | 3/3, 3/3 | 3/3, 3/3 |
| robot1 x 범위 | -19.5 ~ 4.7 | -11.3 ~ 3.5 | -17.8 ~ 6.6 | **-9.6 ~ 6.8** |
| 깊이 장애물 칸 (끝) | 18,897 | 17,078 | 11,456 | **6,223** |
| RTF 평균 / 최저 | 0.71 / 0.59 | 0.70 / 0.60 | 0.80 / 0.68 | 0.77 / 0.67 (녹화 중) |

- SLAM 위치 오차 0.029 / 0.106 m. 매퍼 위치 조회 5,600여 번 중 약 9% "아직 안 옴" (379번 기다려 씀, 151번 이상 버림).
- (참고: 창 모드 live_1639 의 "탐색 650초" 는 벽시계, 창 2개라 RTF 0.45, 시뮬로는 252초)
- (기록마다 다름: off1 RTF 0.71/0.59 — E12 표 / 0.71/0.66 — E07 표. off1 x 범위 최소 -19.5 — E12 / "멀게는 x -20.5" — E12 관찰문 · E10 (ray8 주행의 (-20.5, 4.8)). 같은 수치인지 다른 주행인지 출처에 구분 없음)
- 결론: **채택 (범위 밖 길 막기 · 시각 맞춘 매퍼 · 갇힘 종료)**. 확인 1번. 남은 것: 북쪽 벽 바깥 통로 (y 9~9.9) 를 범위 안으로 봄 → `INT4_BOUNDS` y 최대 8.5 후보 (미정). test1 원본 매퍼에도 같은 "최신 위치 대신 쓰기" 있음.
- 그림·영상: Release `S2_map_before_after.png`, `S2_depth_time_shift.png`, `S2_bounds_fix_full_run1.mp4`, `S2_problem_out_of_bounds_shadow3.mp4` (로컬 없음). 로컬 영상: `~/ares_logs/int4slam/S2_run1/isaac.mp4` (249.04 s), 문제 장면 원본 `~/ares_logs/int4slam/shadow3/isaac.mp4`. 로컬: `~/ares_logs/int4slam/live_1639/`, `~/ares_logs/int4slam/off1/`, `~/ares_logs/int4slam/off2/`
- 커밋: `53e9df1a` fix(int4): 탐색 범위 밖 길 막기, 깊이 카메라 가짜 벽, 갇혔을 때 끝내기 · `4f1df8b6` docs(int4): E12 범위 이탈과 가짜 벽 기록
- 출처: E12_bounds_and_phantom/README.md, E12 metrics.json

---

### E13 · robot1 광선 라이다를 기본값으로 (RTX vs ray)

- 날짜: 2026-12-13 (S3_rayA 18:08 ~ S3_rayA_film 18:30)
- 목적: E10 에서 빠진 충돌 모양 · 스캔 겹침 · 전체 주행 2번 채우기.
- 바꾼 것: robot1 `--lidar1 ray` 기본, 사람 메시에 충돌 모양 (`sim_2robots.py --people-solid on`, 기본).
- 설정: 실험1 = shadow3, on1, shadow2 (두 라이다 동시 기록) 를 정답 위치로 쌓아 비교 (`overlap.py`). 실험2 = 전체 시나리오, SLAM 그림자, 녹화 끔, 배치 A (0,0.8)(5.5,3.2)(-4,-0.5) / B (-6.3,-1.8)(1.6,4.2)(9.0,-0.8).
- 핵심 수치:

| 물체 | RTX | 광선 |
|---|---|---|
| 벽 · 가구 | 보임 | 보임 |
| 잔해 더미 | 보임 | 대부분 (몇 조각 안 보임: (-10.5, 4.9), (4.9, 3.8)) |
| 사람 3명 | 77 ~ 135 칸 (metrics: 84, 77, 135) | **0 ~ 10 칸** (metrics: 0, 0, 10) |

- 같은 순간 같은 방향 거리 차: 중앙 0.000 m, 81% 5 cm 안, 89% 10 cm 안 (metrics 0.893), 30 cm 넘음 0.056 (metrics 만). RTX 에만 보인 벽 칸 4.9%, 광선에만 0%.

| | A 광선 | A RTX | B 광선 | B RTX |
|---|---|---|---|---|
| RTF 평균 / 최저 | **0.87 / 0.77** | 0.80 / 0.70 | **0.87 / 0.77** | 0.80 / 0.70 |
| 시간 | **195 s** | 242 s | **162 s** | 227 s |
| 찾은 / 잘못 / 지원 | 3/3, 0, 3/3 | 3/3, 0, 3/3 | 3/3, 0, 3/3 | 3/3, 0, 3/3 |
| 넘어짐 / 끼임 | 0 / 0 | 0 / 1 | 0 / 0 | 0 / 0 |
| robot1 걸은 거리 | 106 m | 134 m | 85 m | 120 m |
| SLAM 위치 평균 / 최대 | 0.012 / 0.032 m | 0.034 / 0.122 m | 0.017 / 0.073 m | 0.022 / 0.074 m |

- metrics.json 원값: RTF A광선 0.871/0.767, A RTX 0.796/0.70, B광선 0.872/0.769, B RTX 0.795/0.702 (README 는 반올림). 녹화한 A 광선 (S3_rayA_film): 3/3, 231 s, RTF 0.85 (metrics: 최저 0.74, 거리 114 m, 위치 0.019/0.089 m).
- 결론: **채택 (robot1 광선 라이다 기본)**. 두 배치 모두 더 빠르고 결과 같거나 나음. 원복: `--sim "--lidar1 rtx ..."`. 주의: 배치마다 1번 (같은 A 광선 195 s vs 231 s), 광선 라이다는 잡음 없는 이상 센서 · 늘 수평이라 실제 RPLIDAR 보다 유리. **robot2 는 12/12 부터 광선이라 그동안 사람을 라이다로 못 봤음** → 충돌 모양으로 해결.
- 그림·영상: Release `S3_scan_overlap.png`, `S3_people_solid.png`, `S3_lidar1_ray_full_run.mp4` (로컬 없음). 로컬 영상: `~/ares_logs/int4slam/S3_rayA_film/isaac.mp4` (288.84 s). 로컬: `~/ares_logs/int4slam/S3_rayA/`, `~/ares_logs/int4slam/S3_rtxA/`, `~/ares_logs/int4slam/S3_rayB/`, `~/ares_logs/int4slam/S3_rtxB/`, `~/ares_logs/int4slam/S3_people_solid/`
- 커밋: `aac04966` feat(int4): robot1 광선 라이다를 기본값으로 (E13), 사람에게 충돌 모양, --slam on · --only 추가
- 출처: E13_lidar1_full/README.md, E13 metrics.json

---

### E14 · `--slam on`: SLAM 지도 · 위치로 전체 임무

- 날짜: 2026-12-13 (S4_onA 18:37, S4_onB 18:43, S4_onA_film 18:48)
- 목적: 그림자 모드가 아니라 SLAM 지도 · 위치로 실제 주행.
- 바꾼 것: 벽 지도 = slam_toolbox `/map`, `map → robot1/odom` = slam_toolbox, 낮은 장애물 = 매퍼 (SLAM 위치 기준, `/map_obstacles`), 탐색기 · Nav2 · 관제 · 웹 = 합친 지도 `/map_fused`. 웹 단추 [매퍼 지도] → [주행 지도].
- 설정: `--slam on`, 배치 A, B 1번씩 (녹화 끔) + A 녹화 1번. mapper `--slam-on`.
- 핵심 수치:

| | A | B | A (녹화) | 비교: 그림자 A / B (E13) |
|---|---|---|---|---|
| 찾은 / 잘못 / 지원 | 3/3, 0, 3/3 | 3/3, 0, 3/3 | 3/3, 0, 3/3 | 3/3, 0, 3/3 |
| 시간 | 219 s | 247 s | 215 s | 195 s / 162 s |
| 넘어짐 / 끼임 | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 |
| RTF 평균 / 최저 | 0.87 / 0.78 | 0.87 / 0.77 | 0.85 / 0.75 | 0.87 / 0.77 |
| SLAM 위치 평균 / 최대 | 0.021 / 0.070 m | 0.017 / 0.065 m | 0.016 / 0.053 m | 0.012 / 0.032, 0.017 / 0.073 m |
| robot1 거리 | 120 m | 135 m | 108 m | 106 m / 85 m |

- 원점: 보정 없이 시작 0.000 m, 최대 0.07 m → `map → robot2/odom` 고정 (0) 그대로 맞음. SLAM 벽의 97% 가 매퍼 벽 5 cm 안, 100% 가 10 cm 안 (S3_rayA 와 비교).
- 본 문제: 3번 모두 보급로봇 기지 (8.0, -1.6) 가 "몸이 안 들어가는 틈" → 옆자리로 감 (라이다에서 robot2 를 지워 '모름' 으로 남는 것으로 봄). 수정 (`6540f7d1`) 은 이 세 주행엔 없고 S5b_forced 1번에서 안 나옴 (E15). 녹화 주행에서 (0, 0.8) 사람이 (0.60, 1.12) 로 0.7 m 빗나감 (SLAM 오차로 설명 안 됨, 원인 미조사).
- 결론: **채택 → 이후 기본값**. 3번 모두 완료 3/3, 결과 · RTF 는 그림자와 같음. 시간이 더 길지만 1~2번이라 SLAM 탓인지 모름. 12/13 엔 기본 꺼짐 (`b0d24b02`, `1ec2f2d7` "기본은 아직 off"), 12/15 version2 에서 기본 on (`78b5ce79`).
- 그림·영상: Release `S4_maps_slam_on.png`, `S4_pose_error.png`, `S4_slam_on_full_run1.mp4` (로컬 없음). 로컬 영상: `~/ares_logs/int4slam/S4_onA_film/isaac.mp4` (270.60 s). 로컬: `~/ares_logs/int4slam/S4_onA/`, `~/ares_logs/int4slam/S4_onB/`
- 커밋: `aac04966` (--slam on 추가), `31ce6e69` docs(int4): E14 --slam on 전체 임무 기록, `6540f7d1` fix(int4): … --slam on 에서 보급로봇 기지 칸 비우기, `b0d24b02` feat(int4): SLAM 지도 · 위치로 실제 주행하는 --slam on (기본 꺼짐, 병원 전체 지원), `1ec2f2d7` [slam] --slam on…, `78b5ce79` [defaults] version2 기본값: … SLAM on …
- 출처: E14_slam_on/README.md, E14 metrics.json, VERSION2.md, VERSION3.md 기본값 표

## 2. 탐색 (SCOPE) · 사람 놓침

> 🎬 영상: [`docs-videos-explore`](https://github.com/qownsdud/ares/releases/tag/docs-videos-explore) (43개) · 대표 영상: [`docs-videos-highlights`](https://github.com/qownsdud/ares/releases/tag/docs-videos-highlights)

**왜 이렇게 골랐나 (요약)**
- 놓친 사람은 YOLO 가 못 본 것이 아니라 가려져 잠깐만 보였기 때문 → 다시 보러 가기 (E15).
- 옆 사람 지나침 (E25), 한쪽 벽 탐색 (E26 폐기), 멈추지 않고 찾기 (E35 보류) 는 추천 · 보류에 머물렀다. 무작위 배치 (E17, E27) 로 견고성을 확인.
- SCOPE 탐색기와 예전 탐색기의 비교 (E30) 는 스크립트만 있고 결과가 없다 → 빠진 기록.

### E15 · shadow3 에서 놓친 사람 → 다시 보러 가기

- **날짜**: 2026-12-13 (커밋 시각 19:06)
- **목적**: 낮 주행 shadow3 에서 (5.5, 3.2) 의 사람을 놓친 원인 찾기 (최단 1.8 m 까지 지나감).
- **바꾼 것**: `t1_nodes.py` 플래너. 4번 미만으로 본 사람은 안 본 곳보다 **먼저** 다시 보러 간다. 약 2.3 m 떨어진 자리, 두 번째는 75도 넘게 다른 쪽에서, 사람마다 두 번까지.
- **설정**: 원인 확인은 녹화 카메라를 YOLO 에 다시 넣음 (`reyolo.py`, 신뢰도 0.35). 전체 주행 S5_recheck (평소), S5b_forced (`--slam on`, 시험용 사본에서 (5.5,3.2) 사람의 횟수를 2로 묶음). 목표 고르기만 `recheck_test.py`.
- **핵심 수치**

| 항목 | 값 |
|---|---|
| 카메라 앞쪽에 들어온 프레임 / 0.35 넘은 프레임 / 최고 | 33장 / 7장 / 0.68 (모두 3.6 ~ 4.4 m, 0.8초 사이) |
| 가까이 (1.8 ~ 3.5 m) 갔을 때 신뢰도 | 0 (휠체어 · 안내대가 가림) |
| 탐지 노드에 남은 횟수 / 후보 조건 | 2번 / 3번 이상 |
| 2.3 m 를 고른 근거: 0.35 넘은 비율 | 2 ~ 3 m 에서 88 ~ 100%, 1.6 ~ 2 m 에서 21% |
| S5_recheck (265초) | 3/3, 잘못 찾음 0, 지원 3/3, 다시 보러 가기 0번 (2.3 m 로 바꾸기 전 코드) |
| S5b_forced (300초) | 3/3, 잘못 찾음 0, 지원 3/3, (5.0,5.4) 와 (7.5,4.4) 두 방향으로 실제로 감 |
| RTF 평균 / 최저 (metrics.json) | S5_recheck 0.85 / 0.75, S5b_forced 0.85 / 0.74 |

- **결론**: **채택 (legacy 탐색기에만).** "YOLO 가 못 본 게 아니라 휠체어에 가려 잠깐만 보였고, 제대로 다시 보러 가지 않아 놓쳤다." 다시 보러 가는 동작은 확인했지만, 이것으로 더 많이 찾는지는 확인 못 함 (README). E17 에서는 저절로 15번 일어나 새로 찾은 사람 0 (시간만 듦).
  - 지금 기본 탐색기(SCOPE, `origin/version3`)의 `scope_explorer*.py` 에는 다시 보러 가기가 없고, `t1_nodes.py` (`--explorer legacy`) 에만 있다 (`git grep` 으로 확인).
- **그림 · 영상**: `~/ares_media/int4night2/S5_missed_person_frames.jpg`, `~/ares_media/int4night2/S5_forced_recheck_full_run1.mp4`, `~/ares_media/int4night2/S5_recheck_full_run1.mp4`. 원본 기록 `~/ares_logs/int4slam/shadow3/`, `~/ares_logs/int4slam/S5_recheck/`, `~/ares_logs/int4slam/S5b_forced/`
- **커밋**: `6540f7d1` fix(int4): 잠깐만 본 사람은 두 방향에서 먼저 다시 보러 가기, --slam on 에서 보급로봇 기지 칸 비우기 · `5e3ae9a5` docs(int4): E15 놓친 사람 원인과 다시 보러 가기 기록
- **출처**: `int4/slam_records/E15_missed_person/README.md`, `metrics.json` (feature/int4-bench)

---

### E17 · 사람 자리를 무작위로 바꿔도 찾는가

- **날짜**: 2026-12-13 (커밋 20:46)
- **목적**: 이슈 댓글 질문 "사람 위치를 랜덤으로 둬도 다 찾는 건가?" (그때까지 고정 배치 2개).
- **바꾼 것**: 무작위 배치 도구 `randppl.py <씨앗>` (벽 · 가구에서 0.5 m, 서로 2.5 m, 출발점에서 2 m 넘게).
- **설정**: `--slam on --yolo finetuned --imgsz 640`, 씨앗 1 ~ 6 (1 ~ 4 는 선 사람 3, 5 ~ 6 은 서기 · 옆 · 엎드림).
- **핵심 수치**

| 항목 | 값 |
|---|---|
| 찾은 사람 | 18/18 |
| 잘못 찾음 (합) | 5 (진짜 사람인데 자리 틀림 2 · 진짜 잘못 2 · 알 수 없음 1) |
| 지원 | 18명 모두 |
| 시간 | 평균 261 s (198 ~ 361 s) |
| 넘어짐 / 끼임 | 0 / 0 |
| RTF | 0.84 ~ 0.87 |
| 다시 보러 가기 (E15) | 저절로 15번, 새로 찾은 사람 0 |

- **결론**: **채택 (시험 방법).** 빈 바닥이면 자리를 바꿔도 18/18. 대신 잘못 찾음이 고정 배치보다 많다 (고정 6번 0건, 무작위 6번 5건). 원인 2건은 휠체어 · 의자 너머 사람의 깊이를 앞 가구에서 읽은 것 (박스 안 깊이 25% 값) → E29 에서 다시 봄.
- **그림 · 영상**: `~/ares_media/int4night2/R_random_false_detections.jpg`, `~/ares_media/int4night2/R_random_seed5_full.mp4`. 원본 기록 `~/ares_logs/int4slam/R_seed1/` ~ `R_seed6/`, `~/ares_logs/int4slam/s17.json`
- **커밋**: `6d97cfcc` docs(int4): E16 누운 사람 · 미세조정 YOLO, E17 무작위 자리 기록
- **출처**: `int4/slam_records/E17_random_places/README.md`, `metrics.json` (feature/int4-bench)

---

### E25 · 옆의 사람을 지나치는 문제 (작업 13)

- **날짜**: 2026-12-14 (커밋 00:13)
- **목적**: 사람 옆 0.8 m 를 지나가면서도 못 찾는 원인과 대책.
- **바꾼 것**: `--side turn|head|fov120` (기본 off), 지나침 지표 도구 `int4/tools/metrics.py`.
- **설정**: 배치 C (벽 옆), D (모퉁이 뒤) 각 1번, A 각 2번. `--slam on`, 미세조정 YOLO 640.
- **핵심 수치**

| | 고정 | `--side turn` | `--side fov120` | `--side head` |
|---|---|---|---|---|
| 주행 수 | 4 | 4 | 4 | 2 (C, D) |
| 지나침 (이미 찾은 사람 포함) | 15 / 38 (39%) | 10 / 31 (32%) | 8 / 33 (24%) | 7 / 15 (47%) |
| 아직 못 찾은 사람을 지나침 | 0 | 0 | 0 | 0 |
| 마지막 사람 확정 [s] | 119 | 95 | 68 | 110 |
| 임무 시간 [s] | 304 (228 ~ 413) | 248 (219 ~ 269) | 252 (167 ~ 405) | 284 (255, 314) |
| 잘못 찾은 후보 (합) | 6 | 1 | 5 | 3 |
| RTF 평균 | 0.86 | 0.86 | 0.86 | 0.74 |

옛 주행 28번: 정면 (45도 안) 지나침 1 / 22, 옆 (45 ~ 135도) 5 / 16, 뒤 1 / 1. 그중 4번은 배치 A (5.5, 3.2) 사람 옆을 4.7초 지나가는데 사람 방향이 46 ~ 51도 (화면 끝 43도 바로 바깥).
- **결론**: **보류 (추천만, 기본값 안 바꿈).** 추천 `--side fov120`. 새 주행 14번에서 "아직 못 찾은 사람 지나침" 이 0번이라 효과를 같은 장면으로 직접 보이지 못함, 방법마다 2 ~ 4번뿐.
  - `origin/version3` 의 시뮬 카메라는 `focalLength 11.0`, `horizontalAperture 20.955` 고정이고 `--side` · `--cam-fov` 옵션이 없다 (`git grep` 으로 확인). 이 값의 수평 시야각은 약 87도 (**추정**: 2·atan(20.955 / 2 / 11) 로 계산).
- **그림 · 영상**: `int4/slam_records/E25_side/side_miss.png`, `curve.png` (feature/int4-bench), 사본 `~/ares_media/int4night2/E25_side_miss.png`, `~/ares_media/int4night2/E25_curve.png`. 영상 `~/ares_media/int4night2/E25_pass_by_side_before.mp4`, `~/ares_media/int4night2/E25_found_fov120_after.mp4`, `~/ares_media/int4night2/E25_fov120_full_run1.mp4`. 기록 `~/ares_logs/int4slam/S13_*`, `~/ares_logs/int4slam/s13_all.json`
- **커밋**: `564ccfa3` feat(int4): 옆 사람 지나침을 줄이는 옵션 --side turn|head|fov120 (기본 off), 지나침 · 탐색 비율 지표 도구 · `7715ff07` docs(int4): E25 옆 사람 지나침 비교, 위치 오차 도구
- **출처**: `int4/slam_records/E25_side/README.md`, `metrics.json` (feature/int4-bench)

---

### E26 · 한쪽 벽만 따라가는 탐색 (작업 14)

- **날짜**: 2026-12-14 (커밋 00:19 ~ 01:10)
- **목적**: 왼쪽 · 오른쪽 벽을 오가며 같은 곳을 다시 지나는 비율 (35 ~ 43%) 줄이기.
- **바꾼 것**: `--wall-mode one_side` (`int4/wall_follow.py`, 기본 both). 덤으로 `INT4_NAV_GUARD=1` (`int4/nav_guard.py`, 기본 끔).
- **설정**: `--slam on`, DWA, 왼쪽 벽, 미세조정 YOLO, 배치 A · B 각 2번씩.
- **핵심 수치**

| | A 기존 (1, 2) | A 한쪽 (1, 2) | B 기존 (1, 2) | B 한쪽 (1, 2) |
|---|---|---|---|---|
| 탐색 시간 [s] | 238, 285 | 227, 186 | 266, 248 | 355, 269 |
| 다시 지나간 비율 | 35%, 38% | 25%, 10% | 43%, 40% | 47%, 44% |
| 지나침 (아직 못 찾은 사람) | 0/1, 0/1 | 2/2, 0/0 | 0/2, 0/2 | 1/2, 0/1 |
| 찾은 사람 | 3/3 모두 | 3/3 모두 | 3/3 모두 | 3/3 모두 |
| 임무 | 260 s, 413 s | 261 s, 242 s | 316 s, 시간 초과 | 369 s, 285 s |

- **결론**: **폐기 (기본으로 권하지 않음).** A 는 짧아졌지만 (262 → 207초) B 는 길어짐 (257 → 312초), 넷을 합치면 259초와 259초. 못 찾은 사람 지나침이 0/6 → 3/5 로 늘었다.
  - 따로 발견: S14_B_both_2 에서 보급로봇 planner_server "설정 완료" 응답이 사라져 600초 시간 초과 (40여 번 중 처음) → `nav_guard` 를 만들고 E27 에서 시험.
- **그림 · 영상**: `int4/slam_records/E26_wall/paths.png`, `curve.png`, `seen.png` (feature/int4-bench), 사본 `~/ares_media/int4night2/E26_wall_paths.png` · `E26_curve.png` · `E26_seen.png`. 영상 `~/ares_media/int4night2/E26_one_side_A_full_run1.mp4`, `~/ares_media/int4night2/E26_one_side_B_full_run1.mp4`. 기록 `~/ares_logs/int4slam/S14_*`, `~/ares_logs/int4slam/s14_all.json`
- **커밋**: `8f2f58c1` feat(int4): 한쪽 벽만 따라가는 탐색 --wall-mode one_side (기본 both 그대로) · `56a68e5f` fix(int4): 한쪽 벽 탐색이 지도가 작을 때 바로 끝나던 것, 좁은 길목에서 끊기던 것 · `2f513d55` feat(int4): 켜지다 멈춘 Nav2 를 대신 켜는 nav_guard (INT4_NAV_GUARD=1, 기본 끔) · `d202ff2a` docs(int4): E26 한쪽 벽 탐색 비교
- **출처**: `int4/slam_records/E26_wall/README.md`, `metrics.json` (feature/int4-bench)

---

### E27 · 무작위 배치 20번 (씨앗 1 ~ 10 + 확인 11 ~ 20, 작업 15)

- **날짜**: 2026-12-14 (커밋 02:25 ~ 03:53)
- **목적**: 사람 자리 · 자세와 로봇 출발 자리가 바뀌어도 임무를 끝내는지.
- **바꾼 것**: `--seed N` (`int4/scenario.py`). `INT4_SUPPLY_ESCAPE=1` (갇힌 보급로봇 빼내기: Nav2 실패 + 8초 동안 0.3 m 못 움직임 → 잠깐 빼낸 뒤 다시 감, 기본 끔). `INT4_NAV_GUARD=1`.
- **설정**: `full_mission.launch.py seed:=N slam:=on yolo:=finetuned side:=fov120` + 광선 라이다 + `INT4_NAV_GUARD=1`. 확인 주행 11 ~ 20 은 `INT4_SUPPLY_ESCAPE=1` 추가. 고르거나 다시 돌린 것 없음.
- **핵심 수치**

| 항목 | 씨앗 1 ~ 10 | 씨앗 11 ~ 20 | 20번 합 |
|---|---|---|---|
| 임무 완료 | 9 / 10 | 10 / 10 | 19 / 20 |
| 찾은 사람 | 29 / 30 | 30 / 30 | 59 / 60 |
| 물자 전달 / 나온 후보 | 37 / 40 | 39 / 40 | 76 / 80 |
| 잘못 찾은 후보 | 1.1 ± 1.1 | 1.0 ± 1.1 | 1.05 ± 1.1 |
| 임무 시간 (완료한 것) | 247 ± 100 s | 302 ± 76 s | 276 ± 90 s |
| 지원 응답 | 78 ± 79 s | 58 ± 29 s | 68 ± 59 s |
| 로봇 최소 거리 (가장 가까움) | 0.95 (0.35) m | 1.00 (0.57) m | 0.98 (0.35) m |
| RTF 평균 / 최저 | 0.86 / 0.82 | 0.87 / 0.82 | 0.86 / 0.82 |

| 빼내기 시험 (씨앗 3 갇힌 자리, 200초) | 끔 | 켬 |
|---|---|---|
| 빼내기 | - | 1번 |
| 물자 지원 | 0번 | 3번 |

신뢰도 기준 0.6 검토: 씨앗 1 ~ 10 에서는 벗어난 후보 11 → 4, 맞은 것 29 → 28. 씨앗 11 ~ 20 에서는 벗어난 것 10 → 5, 맞은 것 30 → 25 (누운 사람은 0.44 에서도 진짜).
- **결론**:
  - 기준 0.6: **폐기** (새 자료에서 맞은 후보가 줄어듦, 사람을 놓치는 쪽이 더 나쁨). 0.35 유지.
  - `INT4_NAV_GUARD`: **채택 권장** (씨앗 11 에서 실제로 주행을 살림, 337초 완료).
  - `INT4_SUPPLY_ESCAPE`: **채택 권장 (근거 약함)** — 효과의 증거는 같은 자리 시험 1번뿐, 9/10 → 10/10 은 우연 범위 (README).
  - **`origin/version3` 에는 `scenario.py`, `nav_guard.py`, `INT4_SUPPLY_ESCAPE` 가 없다** (`git ls-tree` · `git grep` 으로 확인) → 권장한 두 옵션이 지금 시연 코드에는 들어가지 않았다.
  - 남은 문제: 씨앗 15, 16 에서 보급로봇이 약 60초, 40초 제자리 (자리가 0.3 m 넘게 흔들려 빼내기 조건에 안 듦), 씨앗 16 은 2/3 지원.
- **그림 · 영상**: `int4/slam_records/E27_seeds/curve.png`, `seen.png` (feature/int4-bench), 사본 `~/ares_media/int4night2/E27_curve.png` · `E27_seen.png`. 영상 `~/ares_media/int4night2/E27_seed2_full_run1.mp4`, `E27_seed1_full_slow_run1.mp4`, `E27_seed1_robots_too_close.mp4`, `E27_seed3_again_with_escape.mp4`. 기록 `~/ares_logs/int4slam/S15_seed1/` ~ `S15_seed10/`, `S15c_seed11/` ~ `S15c_seed20/`, `S15_trap_off/`, `S15_trap_on/`, `S15_guardtest/`, `S15_seed3_esc/`, `~/ares_logs/int4slam/seed_metrics.json`, `~/ares_logs/int4slam/s15_metrics.json`
- **커밋**: `76b220cb` feat(int4): 씨앗으로 사람 · 로봇 자리를 정하는 --seed, YOLO 검증 그림 생성기 · `2f513d55` nav_guard · `6ca02ef9` feat(int4): 갇힌 보급로봇 빼내기 (INT4_SUPPLY_ESCAPE=1, 기본 끔), 탐색 비율 그림 · `7fa71d7f` docs(int4): E27 무작위 배치 10번, E29 사람 좌표 정확도 · `7461a39e` docs(int4): E27 확인 주행 (씨앗 11~20)
- **출처**: `int4/slam_records/E27_seeds/README.md`, `metrics.json` (feature/int4-bench)

---

### E30 · SCOPE 와 예전 탐색기 비교 (계획만, 결과 없음)

- 날짜: 12/14. `int4/slam_records/E30_scope/scripts` 만 있음 (커밋 `6b49bb26`, `2086d7ab`).
- 스크립트가 만들 `~/ares_logs/scope/E30_*` 폴더는 없음. `~/ares_logs/scope/full_*`, `percep/*` 안에 `e30_log.txt` 시간 기록만 있음.
- 결론: 비교 주행을 돌리지 않았거나 정리하지 않은 것으로 **추정**. SCOPE 가 기본이 된 근거 실험은 이 문서에서 찾지 못함 (아래 "빠진 기록").

---

### E35 · 멈추지 않고 지나가면서 사람 찾기 (A ~ G 비교)

- **날짜**: 2026-12-15 (README 첫 줄, 커밋 00:34 ~ 06:06)
- **목적**: 로봇1의 카메라 구성 · 걷는 방법 7가지를 같은 조건에서 비교 (issue #2 요청 4).
- **바꾼 것**: `run.py --percep A|B1|B2|C1|C2|D|E|F|G` (기본 off), `--rig`. A = 앞 120도 1대 (기존), B1 = 120도 2대 (좌 +50 · 우 -50도), C2 = 240도 어안을 3장으로 펴서, D = 앞 카메라 ±60도 4초 왕복, E = 몸 돌려 걷기, F = 라이다 덩어리 먼저, G = B 배치 320×240 · 5 Hz. 모든 주행 `--people-solid`.
- **설정**: `--slam on`, `--explorer scope`, 새 YOLO, ROS_DOMAIN_ID 102, seed 1 ~ 6, 시간 제한 600초, 창 없이.
- **핵심 수치** (seed 1 ~ 6, 구성마다 6번 합)

| 구성 | 옆 사람 지나침 | 멈춤 (번 · 초) | 찾은 사람 | 잘못 찾음 | 제한 안에 끝남 | 임무 시간 평균 (최소~최대) | RTF 평균 · 최저 | 두 로봇 최소 거리 (m) |
|---|---|---|---|---|---|---|---|---|
| A | 5/6 | 43 · 43.0 | 18/18 | 6 | 6/6 | 249 (184~345) | 0.802 · 0.68 | 1.04 |
| B1 | 0/5 | 5 · 3.2 | 18/18 | 4 | 6/6 | 204 (115~271) | 0.748 · 0.64 | 0.33 |
| C2 | 0/8 | 6 · 5.6 | 18/18 | 32 | 4/6 | 462 (292~600) | 0.777 · 0.64 | 0.69 |
| D | 2/10 | 5 · 4.0 | 18/18 | 12 | 6/6 | 343 (155~529) | 0.786 · 0.67 | 0.99 |
| E | 4/6 | 3 · 2.2 | 18/18 | 8 | 6/6 | 259 (170~490) | 0.799 · 0.65 | 0.70 |
| F | 10/11 | 6 · 5.2 | 18/18 | 8 | 6/6 | 292 (208~493) | 0.798 · 0.67 | 0.87 |

| RTF 90초 시험 (움직이며 평균 · 최저) | A 0.80 · 0.70 | B1 0.77 · 0.68 | B2 0.66 · 0.59 (탈락) | G 0.70 · 0.63 (탈락) |
|---|---|---|---|---|

| 오프라인 YOLO 재현율 (416장) | 전체 | 옆으로 누움 (가운데/가장자리) |
|---|---|---|
| A 일반 120도 | 67% | 83/58% |
| C1 어안 그대로 | 75% | 62/43% |
| C2 어안 → 3장 | 95% | 88/87% |

- **결론**: **보류.** 후보는 B1 (멈춤 43 → 5번, 옆 지나침 5/6 → 0/5) 이지만 주행 RTF 0.748 이 기준 0.75 에 조금 못 미치고, seed 4 에서 로봇1이 서 있던 로봇2에 닿은 것으로 보임 (0.33 m). 추가 seed 7 · 8 에서 0.42 · 0.47 m, seed 8 에서 B1 도 못 찾은 사람 1명을 지나침 (합 1/8). 카메라를 못 늘리면 D (잘못 찾음 12 를 먼저 줄여야 함). C2 는 잘못 찾음 32 · 시간 초과 2/6, F 는 엎드린 사람 0/24. 기본값 바꾸지 않음.
  - 같은 브랜치의 `b70b8f8c` (라이다로 거리 잴 때 누운 사람 뒤쪽 벽을 잡지 않게, 옆으로 누움 0.72 → 0.14 m) 는 `perception-compare` 백업 브랜치에만 있다 (`git branch --contains` 로 확인).
  - (기록마다 다름: 기준 카메라 시야 — E35 A 는 "앞 120도 1대 (기존 그대로)" / E25 · `origin/version3` 시뮬 카메라는 87도 (E25 README, version3 값은 **추정** 계산). E35 는 SCOPE main 위의 브랜치였고 그때 실행에 `--cam-fov 120` 을 준 것으로 보임 (**추정**: 같은 시기 `~/ares_logs/int4/rehearsal1/cmd.txt` 에 `--cam-fov 120` 이 있음))
- **그림 · 영상**: `int4/slam_records/E35_perception/data/views.jpg` (personal/backup/20261215/feature/perception-compare 에만, 이 PC 파일 사본 없음). 영상 `~/ares_logs/percep/film/compare_A_B1_D_seed1_x4.mp4`, `~/ares_logs/percep/film/pass_person3_seed1_x1.mp4`, `~/ares_logs/percep/film/fisheye_C2_seed1_x1.mp4`. 기록 `~/ares_logs/percep/` (`all.json`, `extra.json`, `offline.json`, `A_s1` ~ `F_s6`)
- **커밋**: `3f56125c` feat(int4): E35 카메라 구성 B1/B2/C/D/G (--rig, 기본 끔), 오프라인 확인 도구 · `2693fde0` feat(int4): E35 사람 찾는 방법 비교 --percep A~G (기본 끔), 채점 · 주행 도구 · `b70b8f8c` fix(int4): 라이다로 거리 잴 때 누운 사람 뒤쪽 벽을 잡지 않게 (옆으로 누움 0.72 → 0.14 m) · `d4df8c7b` feat(int4): E35 비교 영상 도구, ... · `e687f5cf` docs(int4): E35 멈추지 않고 사람 찾기 A~G 비교 결과
- **출처**: `int4/slam_records/E35_perception/README.md` (`git show personal/backup/20261215/feature/perception-compare:...`), issue #2 요청 4 결과 댓글, `~/ares_logs/issue_night_1214/morning.md`

## 3. 경로 · DWA · Nav2

> 🎬 영상: [`docs-videos-path`](https://github.com/qownsdud/ares/releases/tag/docs-videos-path) (42개) · 대표 영상: [`docs-videos-highlights`](https://github.com/qownsdud/ares/releases/tag/docs-videos-highlights)

**왜 이렇게 골랐나 (요약)**
- 탐색 이동은 DWA 유지 (E20: Nav2 가 1.8배 오래 걸림, 단 속도 제한이 달랐음). 몸 빼기가 범위를 지키게 (E24).
- 의자 밑으로 들어가는 원인은 "센서가 못 보고 DWA 가 잊음" → **깊이 기억 8 s** (E36). A* 와 DWA 폭을 맞춰 **반폭 0.25 m** (E40). 큰 회전 중 앞이 가까우면 전진 0 (**turn-stop**, E44, 미병합 브랜치 기본).
- 남은 문제: 탐색은 DWA 로 들어간 좁은 방에서 Nav2 귀환 경로를 못 만듦 (12/16).

### E20 · 탐색 이동을 Nav2 로 (`--explore nav2`) vs DWA

| 항목 | 내용 |
|---|---|
| 날짜 | 12/13 |
| 목적 | 탐색 중 이동을 DWA 대신 Nav2 에 맡기면 나은지 |
| 바꾼 것 | 목표는 지금 탐색기 (frontier) 가 고르고 길 · 이동은 Nav2. 목표를 벽 · 가구에서 0.8 m 떨어진 자리로 옮김 |
| 설정 | 배치 A, `--slam shadow`, 광선 라이다, 기본 YOLO. 최종 코드끼리 2번씩 |
| 출처 | 태그 `int4-nav2explore-1213` 의 `int4/slam_records/E20_nav2_explore/README.md` (version3 에는 없음) |

| | DWA 1 | DWA 2 | Nav2 4 | Nav2 5 |
|---|---|---|---|---|
| 전체 임무 [s] | 160 | 227 | 404 | 289 |
| 탐색 시간 [s] | 152 | 216 | 384 | 263 |
| 이동 거리 [m] | 87 | 95 | 155 | 91 |
| 다시 지나간 비율 | 28% | 25% | 56% | 30% |
| 평균 속도 [m/s] | 0.73 | 0.80 | 0.50 | 0.44 |
| 카메라 50% / 90% 도달 [s] | 59 / 79 | 76 / 98 | 135 / 201 | 110 / 170 |
| RTF | 0.87 | 0.85 (녹화) | 0.87 | 0.86 (녹화) |

- 모두 3/3 발견, 잘못 찾음 0, 지원 3/3, 넘어짐 0, 끼임 0.
- 고치기 전 Nav2 1번: 600초 초과, 끼임 5, **건물 밖으로 나감** (y 34.9 m 까지). 범위 밖이 Nav2 지도에서 벽이라 길을 못 찾는데 10초마다 "몸 빼기" 가 더 밖으로 밀었다 → Nav2 지도 울타리를 0.4 → 1.2 m 바깥으로. 몸 빼기가 범위를 보지 않는 문제는 E24 에서 고침.
- **결론: 폐기 (DWA 유지).** 평균 탐색 시간 184 s 대 324 s 로 Nav2 가 1.8배. 단 최대 속도가 DWA 1.0 · Nav2 0.6 m/s 라 같은 조건 비교가 아님 (README 에 명시).
- 그림·영상: `~/ares_media/int4night2/S9_compare.png`, `S9_paths.png`, `S9_explore_dwa_run2.mp4`, `S9_explore_nav2_run5.mp4`. 로그 `~/ares_logs/int4slam/S9_*`.
- 커밋: `4b7dfefd` docs E20 Nav2 탐색과 DWA 비교, `c0557471` 건물 밖으로 나간 것 정정, `cfea49f0` 탐색 비율 지표 소급.

---

### E24 · 몸 빼기가 탐색 범위를 지키게

- **날짜**: 2026-12-13 (커밋 22:25 ~ 22:35)
- **목적**: E20 첫 Nav2 주행에서 정찰로봇이 y 34.9 m 까지 건물 밖으로 나간 원인 고치기.
- **바꾼 것**: `int4/escape.py` (기본 설정에 적용). 범위 밖 (0.4 m 여유) · 지도에서 벽인 쪽은 고르지 않음, 옆 · 대각선도 봄, 갈 수 있는 거리만큼만. 낮은 잔해는 막지 않음. 범위를 1 m 넘게 벗어나면 안쪽으로 되돌림.
- **설정**: 계산 시험 + 전체 주행 S24_escape (배치 A, `--slam on`), S24_outside (건물 밖 (2.0, 12.5) 에서 시작, 150초).
- **핵심 수치**

| 시험 | 옛 방법 | 새 방법 |
|---|---|---|
| E20 에서 막혔던 자리 26곳 (계산) | 밖으로 18, 벽 쪽 2 | 밖으로 0, 벽 쪽 0 |
| 지도의 무작위 자리 13,776곳 (계산) | - | 밖으로 2, 벽에 닿음 113 (0.8%) |
| S24_escape | | 270초 완료, 3/3, 지원 3/3, RTF 0.84 (녹화), y 최대 9.9, 몸 빼기 0번 |
| S24_outside | | 몸 빼기 2번으로 4초 만에 범위 안 (y 9.9), 다시 나가지 않음 |

- **결론**: **채택 (feature/int4-bench 에서).** 단, 정상 주행에서 몸 빼기가 일어나는 장면은 안 나옴. **`origin/version3` 의 `mission_bridge.py` `unstick()` 은 "Nav2 적용 전 main 135d138 의 unstick 그대로" 로 범위 · 벽을 보지 않고, `int4/escape.py` 파일도 없다** (`git ls-tree` · 코드로 확인) → 지금 시연 코드에는 이 수정이 들어가 있지 않다.
- **그림 · 영상**: `~/ares_media/int4night2/E24_escape_fix_full_run1.mp4`. 원본 `~/ares_logs/int4slam/S24_escape/isaac.mp4` (README: 끝난 뒤 실수로 두 번째 임무가 시작됨, 숫자와 영상은 첫 임무만), `~/ares_logs/int4slam/S24_outside/`, `~/ares_logs/int4slam/esc/`
- **커밋**: `1f7026ee` fix(int4): 몸 빼기가 탐색 범위 밖이나 벽 쪽으로 가지 않게, 범위를 벗어나 있으면 안쪽으로 되돌리기 · `3076ffea` docs(int4): E24 몸 빼기 수정 기록
- **출처**: `int4/slam_records/E24_escape/README.md`, `metrics.json` (feature/int4-bench)

---

### E36 · DWA 설정 비교 · 의자 밑으로 들어가는 문제

| 항목 | 내용 |
|---|---|
| 날짜 | 12/15 밤 |
| 목적 | 정찰로봇 (robot1) 이 둥근 의자에 올라타거나 밑으로 들어가는 원인 찾기. DWA 값을 바꾸면 더 빠르고 덜 서고 의자를 피하는지 |
| 바꾼 것 | DWA 값을 `ARES_DWA` (JSON) 로 바꿀 수 있게 함. 묶음별 한 가지씩: S 속도, W 회전, N 후보 수, H 장애물 가중치, T 내다보기, G 목표 가중치, R 띠 반폭, **D 깊이 기억 (최근 N 초 안에 본 깊이 장애물 칸도 채점)** |
| 설정 | 기준 `main 14ad6a9` (DWA 기본, `look_time 0`), 반폭 0.33, 기억 0. 코스 도구 `int4/tools/dwa_course.py` (사람 없음, SLAM 끔, 관제 다리 없음). 고른 설정: `--dwa-config int4/config/dwa_depth_memory.json` (`depth_memory 8`) |
| 출처 | `int4/slam_records/E36_dwa_tune/README.md` (v3), GitHub 이슈 #3 [1-1]~[1-5], 원본 `~/ares_logs/night_1215/dwa/` |

**의자 원인 (README §2, 이슈 #3)**: 앉는 판 **0.73 m**, 등받이 1.05 m, 가운데 기둥 + 바닥 다리 끝 0.15 m. 라이다 (바닥 위 0.47 m) 는 기둥만 봄. 깊이 카메라는 판을 **약 0.95 m 보다 멀 때만** 봄. DWA 는 그 순간 한 장만 써서 가까워지면 판을 잊음 → `free 2.4 m` 로 판단 → 판 밑으로 전진. 원 장면: 12/15 PC A 주행 t=213~226 s, 몸 기울기 33°, 13 초 끼임, 몸 높이 0.34 → 0.25 m (이슈 #3).

**한 가지씩 바꾸기 (C1~C3 × 2번, C4 × 2~4번)**

| 설정 | C1~C3 시간 합 [s] | C4 의자 들어간 번 | C4 시간 [s] | C4 정지 % | 기울기 최대 | 끼임 (전체) |
|---|---|---|---|---|---|---|
| 기준 | 75.8 | 4/4 | 22.7 | 2.9 | 23° | 4 |
| H 장애물 ×1.5 / ×2 | 76.4 / 79.8 | 2/2 / 2/2 | 44.8 / 35.6 | 25.9 / 12.6 | 29° / 26° | 9 / 8 |
| G 목표 ×0.7 / ×1.3 | 76.0 / 76.2 | 1/2 / 3/4 | 20.0 / 28.3 | 8.3 / 4.6 | 18° / 20° | 1 / 7 |
| R 띠 +5 / +10 cm | 76.2 / 75.6 | 2/4 / 1/2 | 20.7 / 18.0 | 3.0 / 1.7 | 33° / 19° | 1 / 0 |
| D 깊이 기억 2 s | 76.5 | 0/4 | 20.4 | 2.0 | 13° | 1 |
| **D 깊이 기억 8 s** | 76.8 | **0/4** | **19.0** | 1.1 | 12° | **0** |

**고른 설정 (조합 표)**: D 8 s 하나만 — 도착 13/13, C1/C2/C3/C4 27.7 / 21.5 / 27.2 / 19.0 s, 가구 들어감 0, 넘어짐 0, 끼임 0, 틱 ms 5.3 / 458, RTF 0.87.

**전체 주행 (full_slam_1 배치 5명, 3600 s, 1번씩)**

| | 지난 main `full_slam_1` (12/14) | 기준 (main `14ad6a9`) | D 깊이 기억 8 s |
|---|---|---|---|
| 임무 결과 | 끝나지 않음 (773 s 책상에 걸림, 복귀 실패) | COMPLETED | COMPLETED |
| 찾은 사람 | 2 / 5 | 4 / 5 | 5 / 5 |
| robot1 가구 상자 안 | 책상 54번 · 109 s | 의자 1번 · 1.0 s | 의자 3번 · 3.8 s |
| robot1 기울기 최대 · 넘어짐 · 끼임 | 28° · 0 · 12 | 30° · 0 · 5 | 23° · 0 · 3 |
| RTF 평균 / 최저 | 0.78 / 0.71 | 0.79 / 0.75 | 0.78 / 0.73 |

- **결론: 채택 (12/16 v3 기본값으로)**. 원인이 "센서가 못 보고 DWA 가 잊음" 이라 가중치 · 속도 · 후보 수로는 안 고쳐지고, 깊이 기억 8 s 만 C4 의자 0/4 로 고치면서 다른 코스 시간은 같음. 12/15 밤에는 옵션으로만 넣었고 ("기본값은 바꾸지 않았다", README), 12/16 `c196d62b` 에서 v3 기본 8 s 가 됨. H · T 키우기는 탈락 (C4 헤맴 · 끼임 증가). 1번씩 전체 주행의 5/5 vs 4/5 차이는 설정 때문인지 가를 수 없음 (README).
- 한계 (README): 깊이 기억이 움직이는 보급로봇 자국을 8 s 남길 수 있음 — 전체 주행에서 robot1 끼임 증가는 없었음. 틱 계산이 가끔 250~700 ms 로 튐 (원인 모름).
- 그림·영상: `int4/slam_records/E36_dwa_tune/chair_cause.png` · `e36_summary.png` · `chair_side_by_side.jpg` (v3), `~/ares_logs/night_1215/dwa/e36_summary.png`, `~/ares_logs/night_1215/dwa/s11/chair_01a7.png`, **`~/ares_logs/night_1215/dwa/batchV/chair_C4_side_by_side.mp4`**, `~/ares_logs/night_1215/dwa/batchV/turn_C2_side_by_side.mp4` (Release `night-20261215` 에도 올렸다고 README 에 적힘). README 가 말하는 녹화 번: 기준은 126 초 끼임 · 끼임 풀기 26번 · 기울기 29°, D 8 s 는 30 s 에 도착.
- 커밋: `654d853d` [dwa] ARES_DWA · 깊이 기억 옵션, `420dcc4f` [tools] DWA 시험 코스, `7474879a` [tools] 코스 C4, `9b2df075` [dwa] --dwa-config, `5917bb53` docs(E36), `c196d62b` [version3] 기본 반폭 0.25 · 깊이 기억 8 s.

---

### E40 · A* 막힘 부풀리기 · DWA 몸 폭 띠 맞추기

| 항목 | 내용 |
|---|---|
| 날짜 | 12/16 오후 |
| 목적 | A* 부풀리기 0.28 m 는 버림이라 5칸 = 0.25 m 로 동작 (0.5 m 틈 통과 가능) 인데 DWA 띠 반폭은 0.33 m (0.66 m 틈 필요) → 같은 틈을 다르게 판단해 오락가락 |
| 바꾼 것 | 옵션 `--astar-lethal`, `--astar-ceil`, `--dwa-half-width`. 같이 고침: 컨트롤러가 안 B 칸 목록을 두 번 읽다 죽던 것, 코스 도구 trace.csv 덮어쓰기 |
| 설정 | 오프라인: 기준 지도 · 실제 탐색 지도 2개에서 부풀리기별 도달 넓이. 주행: 안 B 0.12 + DWA 연결, V0 = A* 0.25 / DWA 0.33, V3 = A* 0.25 / DWA 0.25, C4 · C2 각 2번, 화면 + 녹화, RTF 0.82~0.93 (가운데 0.86) |
| 출처 | `int4/slam_records/E40_width/README.md` (v3), `~/ares_logs/day_1216/width/` |

**오프라인: 부풀리기를 넓히면 잃는 곳**

| 지도 | 0.25 에서 몸이 닿는 넓이 | 0.30 m 잃음 | 0.35 m 잃음 |
|---|---|---|---|
| 기준 지도 | — | 0 | 2.5 m² |
| full_D8 | 978 m² | **73 m²** (사람 P2 구역) | 76 m² |
| full_base | 1057 m² | **86 m²** (사람 P2 구역) | 114 m² |

- 그 구역 입구는 잔해 사이 틈 (-40.4, 18.5): 실제 지도에서 **0.55~0.60 m** (5칸이면 이어지고 6칸이면 끊김).

**주행**

| | 도착 [s] | 되돌기 | 의자 근처 최대 기울기 | 몸–문틀 [m] | 접촉 (번) |
|---|---|---|---|---|---|
| V0 C4 1 | **90.0** | **7** | 17.4° | **0** (60~88 s 오락가락) | 2 |
| V0 C4 2 | 24.4 | 0 | **25.7°** | **0** | 3 |
| V3 C4 1 | 30.8 | 2 | 11.2° | 0.11 | 2 |
| V3 C4 2 | **18.0** | 0 | 11.5° | 0.13 | 1 |
| V0 C2 1 / 2 | 21.2 / 23.2 | 0 / 0 | — | — | 0 / 0 |
| V3 C2 1 / 2 | 24.0 / 22.8 | 0 / 0 | — | — | 0 / 0 (몸–장애물 최소 **0.05** / 0.21) |

- **결론**: A* 를 넓히는 V1 (0.30) · V2 (0.33) **폐기** (사람 있는 구역 입구를 막음). DWA 를 A* 에 맞춘 **V3 (반폭 0.25) 채택** → v3 기본 (`c196d62b`). VERSION3.md: "반폭 0.33 은 90 s · 되돌기 7번 · 문틀 접촉, 0.25 는 18~31 s · 문틀 0.11 m 이상". 다만 V3 C2 1 은 몸–장애물 0.05 m 로 좁은 문에서 여유가 줄어듦.
- 첫 세션 V0_C4_1 28.0 s, V3_C4 13.6 · 14.0 s 등은 궤적이 덮어써져 표에서 뺌 (`~/ares_logs/day_1216/width/old_no_trace/`).
- 그림·영상: `int4/slam_records/E40_width/width_real.png` (v3), `~/ares_logs/day_1216/width/offline/width_real.png` · `width_reach.png`, 영상 **`~/ares_logs/day_1216/width/s1/V0_C4_1/isaac.mp4`** (오락가락), `~/ares_logs/day_1216/width/s1/V3_C4_2/isaac.mp4`.
- 커밋: `07fc4cc6` feat(planner,dwa) --astar-lethal · --astar-ceil · --dwa-half-width, `03de31f8` fix(dwa) 안 B 칸 목록 한 번만 읽기 · E40, `c196d62b` [version3] 기본 반폭 0.25.

---

### E44 · 큰 회전 중 전진 멈춤 (`--dwa-turn-stop`)

| 항목 | 내용 |
|---|---|
| 날짜 | 12/17 오전 |
| 목적 | E43 원인 (큰 회전 중 전진 하한 0.28 → 머리가 선반으로 쓸림) 직접 막기 |
| 바꾼 것 | 고른 방향이 **60°** 넘게 틀어지고 몸 앞 **0.45 m** (옆 0.25 m) 안에 장애물 점 (라이다 · 깊이 · 깊이 기억 · step_cells) 이 있으면 전진 · 옆걸음 0, 회전만. `int4/dwa_rules.py turn_stop()`, 테스트 1개 |
| 설정 | E41 시연 후보와 같음 (반폭 0.25, 기억 8 s, `--step-layer --step-dwa`, 낮은 비용 끔, stand-mode policy, 화면 + 웹, SLAM 끔, 사람 없음). C4 × 3, C2 × 1. 비교는 E41 끔 주행 |
| 출처 | `int4/slam_records/E44_turn_stop/README.md` (lowcost), `~/ares_logs/day_1217/E44_turn_stop/README.md` · `results.csv` |

| 주행 | turn-stop | 도착 [s] | 선반 머리 접촉 (최소 여유 m) | 받침 올라탐 | 몸–문틀 [m] | 정지 / 제자리 회전 [s] | 접촉 (몸–장애물 최소 m) | RTF 가운데 |
|---|---|---|---|---|---|---|---|---|
| E41 C4_W0_1 | 끔 | 18.8 | 1 (-0.094) | 0 | 0.19 | 0.2 / 0.2 | 1 (0) | 0.54 |
| E41 C4_W0_2 | 끔 | 14.4 | 0 (0.511) | 0 | 0.14 | 0.2 / 0.6 | 0 (0.04) | 0.67 |
| E41 C4_W0_3 | 끔 | 14 | 0 (0.505) | 0 | 0.09 | 0.2 / 0.4 | 0 (0.03) | 0.65 |
| E41 pre_C4_W0_1_chrome2 | 끔 | 13.2 | 0 (0.513) | 0 | 0.13 | 0.2 / 0.0 | 0 (0.04) | 0.54 |
| E44 C4_T_1 | 켬 | 14 | 0 (0.467) | 0 | 0.13 | 0.2 / 1.2 | 0 (0.09) | 0.66 |
| E44 C4_T_2 | 켬 | 14 | 0 (0.505) | 0 | 0.12 | 0.2 / 1.2 | 0 (0.12) | 0.66 |
| E44 C4_T_3 | 켬 | 16.8 | 0 (0.342) | 0 | 0.13 | 0.2 / 0.0 | 0 (0.13) | 0.66 |
| E44 C2_T_1 | 켬 | 20.8 | 0 (0.575) | — | — | 0.2 / 0.0 | 0 (0.29) | 0.67 |
| E41 C2_W0_1 | 끔 | 21.5 | 0 (0.569) | — | — | 0.0 / 0.2 | 0 (0.28) | 0.66 |

- 기본값 확인 주행 (12/17 10:37, `C4_default_1`, 옵션 없이 run.py 기본): controller.log `ARES_DWA {... "half_width": 0.25, "depth_memory": 8.0, "step_cells": true, "low_cost": 0.0, "turn_stop": true, "turn_stop_deg": 60.0, "turn_stop_front": 0.45}`, `[TURN-STOP] 전진 0 으로 돈 틱 54`. 도착 14.0 s, 선반 여유 0.50 m, 받침 올라탐 0, 문틀 0.13 m, 몸 접촉 0 (최소 0.07 m), RTF 0.66~0.68.
- (기록마다 다름) 멈춤 시간: README 표 C4_T_1 "정지 0.2 / 제자리 1.2", C4_T_2 "0.2 / 1.2" — `results.csv` 의 `stop_all_s` 는 C4_T_1 **1.2**, C4_T_2 **1.4**. 두 값의 정의가 다른 것으로 추정 (합계 / 별도).
- **결론: 채택 — lowcost 브랜치에서 기본 켬** (`3a63f345`, 끄기 `--no-dwa-turn-stop`). 켬 3번 모두 선반 · 받침 · 문틀 접촉 0, 몸–장애물 여유 0.09~0.13 m (끔 0~0.04 m), 도착 · 멈춤 거의 같음, C2 에서 멈춤 늘지 않음. 단 끔의 선반 접촉이 4번 중 1번이라 "켬 3번 0" 은 우연일 수 있음 (README). **v3 · main 에는 아직 없음.**
- 그림·영상: README 그림 없음 (없음). 대표 **`~/ares_logs/day_1217/E44_turn_stop/C4_T_2/W0T_C4_2/isaac.mp4`**, 최악 `C4_T_3/W0T_C4_3/isaac.mp4`, C2 `C2_T_1/W0T_C2_1/isaac.mp4`, 기본값 `C4_default_1/DW0_C4_1/isaac.mp4`, 웹 `<주행>/web.mp4`.
- 커밋 (lowcost): `6b824f6a` feat(dwa) --dwa-turn-stop (기본 끔), `040d7b00` docs(E43, E44), `3a63f345` --dwa-turn-stop 기본 켬, `25232ac9` --step-layer · --step-dwa 기본 켬.

---

### E45 · 오늘 기본값으로 전체 주행 (고정 전 마지막 확인)

| 항목 | 내용 |
|---|---|
| 날짜 | 12/17 (10:42 시작, 900 s 임무) |
| 목적 | 정오 고정 전, 오늘 기본값 (안 B step-layer · step-dwa ON, turn-stop ON, low-cost 끔, half-width 0.25, depth-memory 8 s, stand-mode policy) 으로 전체 병원 1번 |
| 바꾼 것 | 없음 (코드 = lowcost `25232ac9`) |
| 설정 | `python3 -u int4/run.py --log ~/ares_logs/day_1217/E45_full_default/run --people '0.0,0.8,90;14.5,33.0,270,side;23.5,20.2,180;-46.0,2.5,180,prone;-28.0,19.0,270' --time-limit 900 --no-auto-browser` (관제 웹 크롬은 `rec_web.mjs` 로 띄우고 출동 클릭) |
| 출처 | `int4/slam_records/E45_full_default/README.md` (lowcost), `~/ares_logs/day_1217/E45_full_default/` (analysis.json, README.md) |

| 항목 | 값 |
|---|---|
| 끝남 | 임무 종료 (TIMEOUT), 900 s. robot1 은 SCOPE "탐색 끝" (시뮬 835 s, 안 본 곳 8.8 / 880 m2) 뒤 기지 도착, robot2 지원 끝날 때까지 기지 대기 |
| 죽은 노드 | 주행 중 없음 (끝낼 때 SIGINT 로 생긴 종료 오류만) |
| 넘어짐 | 0 |
| 선반 머리 접촉 | 0 |
| 의자 받침 (발–받침 최소) | SM_Chair_01a7 0.059 m (C4 방, 시뮬 712 s 근처), SM_Chair_01a4 0.316 m |
| 몸 상자–기준 지도 막힘 2 cm 안 | 5 번 (문틀 2 · 캐비닛 · 책상 · 의자 01a7). 기준 지도 근사, PhysX 접촉은 확인 안 함 |
| 되짚기 (BREADCRUMB-RETREAT) | 3 번, 모두 (-12.0, 2.7) |
| 30 s 넘는 멈춤 | 1 번: 기지에서 38.6 s (탐색 끝내고 robot2 기다림) |
| 안 B 막힌 칸 | 13794 칸, 그중 기준 지도 막힘에서 0.10 m 넘게 떨어진 칸 2248 (거의 다 가구 바로 옆: 다리 · 아랫단 · 바퀴로 보임) |
| 통로 막음 | 끊긴 넓이 1 m2 넘는 것은 기지 옆 1.2 m2 하나. 복도 · 문은 막지 않음 |
| 사람 (몸 가운데 1.2 m) | **4 / 5**. 놓침 (23.5, 20.2) 서 있는 사람 |
| 후보 | 9 개, **거짓 5** |
| 카메라로 본 비율 | **96.9 %** (1078 / 1112 m2, 기준 지도, 87°, 4 m, 벽 가림) |
| robot1 이동 | 564 m |
| RTF | 중앙 **0.52**, 최소 0.46 (화면 + 녹화 + 웹 크롬 켠 상태) |

- **결론 (README)**: 900 s 동안 멈춤 · 넘어짐 · 선반 머리 접촉 없이 돌았고 robot1 은 시간 안에 탐색을 끝냈다. 의자 01a7 발–받침 0.059 m 는 C4 시험 (0.16 ~ 0.20 m) 보다 가깝다 (올라탄 것인지는 확인 안 함). 사람 1명 놓침, 거짓 후보 5개. 고치지 않음.
- 한계 (README): 접촉은 기준 지도 · 가구 상자 근사. 거짓 후보는 화면으로 아직 확인 안 함. 1번 주행.
- (기록마다 다름: RTF 0.51 — 이 정리 1판의 주행 중 sim.log (11:04) / 중앙 0.52 · 최소 0.46 — E45 README). RTF 0.52 는 E40 의 0.82~0.93 보다 낮음 (원인 미확인, 화면 + 녹화 + 웹 조건).
- 그림·영상: `int4/slam_records/E45_full_default/E45_map.png` (lowcost), `~/ares_logs/day_1217/E45_full_default/run/isaac.mp4` (1798.1 s, 시뮬 화면), `~/ares_logs/day_1217/E45_full_default/web.mp4` (1859.8 s, 관제 웹).
- 커밋 (lowcost): `052f745e` docs(E45) 오늘 기본값 전체 주행 1번 결과. 코드는 `25232ac9`.

---

### 12/16 Nav2 귀환 실패 (좁은 방에서 못 나옴, 번호 없음)

| 항목 | 내용 |
|---|---|
| 날짜 | 12/16 18:53 ~ 19:11 (main 기반 `feature/follow-view`, 불 모드 · 창 모드, `--explore-drive dwa`) |
| 현상 | 탐색 끝 ("카메라로 안 본 곳 119.9 / 769 m2") 뒤 기지 (3.40, 1.25) 로 돌아가는 Nav2 경로 계획이 계속 실패, 로봇이 (-43.3, 9.3) 근처 방에서 제자리 회전 · 뒤로만 반복 |
| 수치 | `nav.log` 의 `failed to plan` 11번, 처음 `from (-43.37, 9.35) to (3.40, 1.25)`, 마지막 `from (-43.70, 9.11)`, `"Failed to create plan with tolerance of: 0.800000"`. RTF 0.37 |
| 원인 | **추정**: 탐색은 DWA (반폭 0.25 m) 로 좁은 틈을 지나 들어갔는데, 귀환은 Nav2 전역 지도 (몸 0.76 × 0.48 m, `inflation_radius: 0.70`, `int4/config/nav2_int4.yaml`) 를 써서 같은 틈을 막힘으로 봄. 틈 폭은 재지 않음. E40 (A*·DWA 폭 맞추기) 과 같은 종류 |
| 결론 | **해결 안 됨 (남은 문제)**. 제안: 귀환 경로를 못 만들면 DWA 로 들어간 길을 되짚기, 또는 Nav2 여유 줄이기, 또는 Nav2 로 나올 수 없는 곳은 탐색하지 않기 |
| 자료 | `~/ares_logs/day_1216/follow_view2/` (nav.log, planner.log, sim.log, trace.csv). 영상 없음 |

## 4. 장애물 · 딛기 판단 (의자 · 선반 · 문틀)

> 🎬 영상: [`docs-videos-obstacle`](https://github.com/qownsdud/ares/releases/tag/docs-videos-obstacle) (55개) · 대표 영상: [`docs-videos-highlights`](https://github.com/qownsdud/ares/releases/tag/docs-videos-highlights)

**왜 이렇게 골랐나 (요약)**
- 턱 시험 (E38): 꽉 찬 상자는 0.20 m 까지 넘지만 바닥에서 뜬 가는 막대는 0.10 m 까지만 → 의자 다리는 "넘을 수 있는 장애물" 이 아님.
- 딛을 수 있는 칸 판단 (안 B) + DWA 연결 (E39) → 미병합 브랜치에서 12/17 기본 켬. 낮은 장애물 비용 (E41) 은 폐기.
- 선반 머리 접촉 (E43) 은 못 본 문제가 아니라 몸 모양 · 회전 방식 문제 → E44 turn-stop.

### E38 · 턱 높이별 걷기 시험

| 항목 | 내용 |
|---|---|
| 날짜 | 12/16 오전 |
| 목적 | Go2 (`mixed_74k` 정책) 가 실제로 넘을 수 있는 턱 높이. 코드의 높이 기준 (매퍼 0.12 / 0.24, DWA 0.14, 낮은 턱 0.07~0.14) 에 측정 근거가 없었음 |
| 바꾼 것 | 코드 변경 없음. 시험 도구 `int4/tools/step_test.py` (빈 장면, 직선 걷기, PhysX 접촉 기록) |
| 설정 | 상자 0.04~0.20 m (깊이 0.30 m), 떠 있는 막대 윗면 0.10 / 0.14 / 0.18 m (폭 6 cm), 병원 의자 `SM_Chair_01a` (다리 끝 / 다리 사이). 0° · 45°, 0.9 m/s (+ 일부 0.4 m/s). 조건마다 5번, 모두 155번 (시뮬 1021 s, RTF 2.06). 바닥 마찰 0.5 / 0.5 |
| 출처 | `int4/slam_records/E38_step_test/README.md` (v3), `~/ares_logs/day_1216/step_test/`, `~/ares_logs/day_1216/legs/` |

| 조건 | 0.9 m/s 정면 | 0.9 m/s 45° | 0.4 m/s 정면 | 기울기 최대 (0.9 정면 / 45° / 0.4) |
|---|---|---|---|---|
| 평지 | 5/5 | - | 5/5 | 4.6° / - / 7.9° |
| 상자 0.16 | 5/5 | 5/5 | 5/5 | 19.9 / 18.6 / 23.8 |
| 상자 0.20 | 5/5 | 5/5 | - | 23.4 / 31.8 / - |
| 막대 0.10 | 5/5 | 5/5 | 5/5 | 15.5 / 17.6 / 13.2 |
| 막대 0.14 | 4/5 | 3/5 | 2/5 | 28.9 / 19.3 / 24.4 |
| 막대 0.18 | 0/5 | 4/5 | 0/5 | 28.8 / 26.7 / 23.7 |
| 의자 다리 끝 | 3/5 | - | - | 28.5 |
| 의자 다리 사이 | 1/5 | - | - | 21.5 |

- 의자 받침 (README §1): 다리 5개 별 모양, 반지름 0.53 m, 폭 약 6 cm, 다리 아랫면 약 0.11 m · 윗면 0.14~0.17 m. 몸 중심이 받침 끝에서 약 0.44 m 안이면 카메라 시야 아래로 빠짐.
- **결론: 근거 자료로 채택 (코드 변경 없음)**. 꽉 찬 상자는 0.20 m 까지 넘지만, 바닥에서 뜬 가는 막대는 0.10 m 까지만 늘 넘음. 실제 의자는 3/5 · 1/5 → "넘을 수 있는 장애물이 아님". 천천히 (0.4 m/s) 가 더 나쁨. 제안 기준 "5/5 + 기울기 ≤ 평지 + 5°" 는 4 cm 상자에서도 10~12° 라 못 씀 → 대안 "5/5 + 기울기 ≤ 20°" (상자 0.16, 막대 0.10, 의자 아님). 이것이 E39 안 B 의 높이 기준 (0.10 → 0.12) 근거.
- 그림·영상: `int4/slam_records/E38_step_test/chair_legs.png` · `step_summary.png` (v3), `~/ares_logs/day_1216/step_test/step_summary.png`, `~/ares_logs/day_1216/legs/chair_legs.png`, 영상 31개 `~/ares_logs/day_1216/step_test/vid/video/` (대표 **`chair_tip_v0.9.mp4`**, `bar0.14_a0_v0.9.mp4`).
- 커밋: `2b040b10` [tools] E38 턱 높이별 걷기 시험 (step_test.py).

---

### E39 · 딛을 수 있는 칸 판단 (안 B) · DWA 연결 · 광선 라이다

| 항목 | 내용 |
|---|---|
| 날짜 | 12/16 (오프라인 → 오후 주행) |
| 목적 | 선생님 피드백 "딛을 수 있는 면을 판단하도록 하라". 의자 받침 같은 낮은 막대를 지도 · DWA 가 막힘으로 보게 |
| 바꾼 것 | 매퍼 `--step-layer` (안 B: 자기 칸 − 0.15 m 안 하위 5% 보다 높으면 100), `--step-dwa` (그 칸을 `/robot1/step_cells` 5 Hz 로 DWA 에 점으로), 기준 rise 0.10 → **0.12 m**, 시뮬 `--step-rays` (아래로 기울인 광선 18줄 × 360) · 매퍼 `--step-src depth|ray|both` |
| 설정 | 오프라인: 병원 높이 스캔 (2.5 cm 칸) + 12/15 `full_D8` 지도. 주행: C4 (끔 / 켬 / 켬+DWA / 0.12+DWA / 광선) 각 2번, C2 1번 |
| 출처 | `int4/slam_records/E39_traversability/README.md` (v3), `~/ares_logs/day_1216/trav/`, `stepB/`, `stepDWA/`, `stepDump/`, `stepB012/`, `stepRay/` |

**오프라인 규칙 비교** (지금 몸 중심이 갈 수 있는 넓이 788 m²)

| 규칙 | 넓이 | 잃는 곳 |
|---|---|---|
| 안 A (반지름 0.15, 상위95%−하위5%) | 744 | 43 m² |
| 안 A + 바닥에서 0.10 | 700 | 88 m² (서쪽 병동 위쪽 43 m² 통째로) |
| **안 B (자기 칸 − 0.15 m 안 하위 5%)** | 781 | 7 m², 1 m² 넘는 조각 없음 |

**C4 주행 (요약)**

| 설정 | 도착 [s] | 받침 올라탐 (횟수) | 최대 기울기 | A* 못 찾음 | 되돌기 |
|---|---|---|---|---|---|
| 끔 1 / 2 | 18.4 / 26.0 | 0 / 0 | 20.4 / 10.6 | 0 / 0 | - |
| 안 B 켬 1 / 2 | 53.2 / 59.8 | 11 / 23 | 21.3 / 26.1 | 26 / 33 | - |
| 안 B (다시) 1 / 2 | 20.0 / 23.2 | 0 / 0 | 9.9 / 16.7 | 0 / 0 | 0 / 0 |
| 안 B + DWA 연결 1 / 2 | 25.2 / 126.4 | 0 / 1 | 14.8 / 12.8 | 0 / 0 | 1 / 13 |
| 0.12 + DWA 연결 (깊이) 1 / 2 | 27.6 / 62.0 | 0 / 0 | 17.8 / 14.5 | - | 0 / 5 |
| 0.12 + DWA 연결 + 광선만 1 / 2 | 22.0 / 23.6 | 0 / **4** | 10.3 / **30.1** | - | 0 / 1 |

- 가짜 막힘: (-44.17, 32.3) 한 곳 11~13칸 (실제 높이 0.06 m 이하 잔해 옆). 기준 0.12 로 올리면 12 → 8칸. 깊이로 0.13~0.15 m 가 보이고 충돌 모양 스캔은 0.057 m → "보이는 모양이 충돌 모양보다 높은 잔해로 추정 (잡음 아님)" (README).
- (기록 안에서 정정) 0.12 깊이 주행 표의 '가짜 막힘 25 · 34 칸' 에는 문짝 줄 (y≈31.6, 바닥에서 4 cm 뜬 실제 물체) 이 들어 있었음 → 빼면 9 · 9 칸 (그 자리 6 · 6).
- 광선 RTF (화면, C4): 광선 없음 0.93 점검 / 0.84~0.88 주행 → 20 프레임 나눔 0.82~0.83 / 0.72~0.76 (2.3 ms/프레임). 광선만은 가짜 막힘 0 이지만 받침 칸 52% 만 잡고 광선 2 에서 4번 올라탐 → "앉는 판에 가려 받침 안쪽을 못 봄" (추정, README).
- B+D 2 · 0.12 깊이 2 의 긴 시간: 받침 칸과 가짜 칸 줄 사이 약 0.6 m 틈을 A* 는 지나가고 DWA 는 몸 폭 띠 0.66 m 로 막힘 → 되돌기 반복 → **E40 의 출발점**.
- **결론**: 안 B + DWA 연결 + 입력 깊이 + 기준 0.12 를 옵션으로 넣음 (v3 기본 끔) → **lowcost 브랜치에서 12/17 기본 켬** (`25232ac9`, E44 확인 주행 근거). 광선 라이다는 **보류** (RTF −0.1, 받침 절반만). 안 A **폐기**.
- 그림·영상: `int4/slam_records/E39_traversability/trav_overview.png` · `trav_zoom.png` · `c4_maps.png` · `c4_dwa_maps.png` (v3), `~/ares_logs/day_1216/trav/trav_overview.png`, `~/ares_logs/day_1216/stepB/c4_maps.png`, `~/ares_logs/day_1216/stepDWA/dwa_maps.png`, 영상 **`~/ares_logs/day_1216/stepB012/1/B012D_C4_1/isaac.mp4`**, `stepB012/2/B012D_C4_2/isaac.mp4`, `stepRay/{1,2}/RAY_C4_*/isaac.mp4`. stepB · stepDWA 는 녹화 없음 (없음).
- 커밋: `d9c4a429` [tools] E39 오프라인, `cdb5758a` feat(mapper) --step-layer, `82db2afd` feat(dwa) --step-dwa, `26aacee4` [tools] 장면 점 기록, `b114579c` 안 B 기준 0.10 → 0.12, `1e5ba5a8` 광선 라이다 --step-rays · --step-src, `f263f403` docs(E39), `25232ac9` (lowcost) --step-layer · --step-dwa 기본 켬.

---

### E41 · DWA 낮은 장애물 비용 (`--dwa-low-cost`)

| 항목 | 내용 |
|---|---|
| 날짜 | 12/17 오전 |
| 목적 | 막힘이 아닌 낮은 칸 (주변보다 0.05~0.12 m 높음, 의자 받침 끝 등) 위를 지나는 궤적 점수를 깎아 평지를 고르게 |
| 바꾼 것 | 매퍼 `INT4_STEP_LOW=1` (낮은 칸을 `step_cells` 에 높이와 함께), DWA 발 띠 (옆 0.25 m, 앞 1.2 m) 가 낮은 칸을 지나는 길이 × 무게를 점수에서 뺌. 무게 3 · 6 (최대 7.2 < 막힘 10). 기본 끔 |
| 설정 | v3 기본 + `--step-layer --step-dwa`, stand-mode policy, 화면 + 관제 웹. C4 무게 0 × 3번, 3 × 1, 6 × 1, C2 무게 0 × 1 |
| 출처 | `int4/slam_records/E41_low_cost/README.md` (lowcost), `~/ares_logs/day_1217/E41_low_cost/README.md` · `results.csv` |

| 실행 | 무게 | 도착 [s] | 받침 올라탐 | 발–받침 최소 [m] | 몸–받침 최소 [m] | 몸–문틀 [m] | 접촉 | RTF |
|---|---|---|---|---|---|---|---|---|
| C4_W0_1 | 0 | 18.8 | 0 | 0.191 | 0.147 | 0.19 | 1 | 0.54 |
| C4_W0_2 | 0 | 14.4 | 0 | 0.159 | 0.137 | 0.14 | 0 | 0.67 |
| C4_W0_3 | 0 | 14 | 0 | 0.196 | 0.162 | 0.09 | 0 | 0.65 |
| C4_W3_1 | 3 | 17.6 | 0 | 0.178 | 0.152 | 0.16 | 1 | 0.55 |
| C4_W6_1 | 6 | 22.4 | 0 | 0.099 | 0.008 | 0 | 1 | 0.66 |
| C2_W0_1 | 0 | 21.5 | — | — | — | — | 0 | 0.66 |

- **결론: 폐기 (옵션만 남김, 기본 끔)**. 무게 0 도 받침 올라탐 0 (C4 4번). 무게 6 은 받침을 크게 돌아 문틀에 닿음 (0 m), 도착 22.4 s 로 가장 나쁨. 무게 3 은 무게 0 과 거의 같은 길. 1번씩이라 효과를 말할 수 없음.
- 정정 (E43): C4_W0_1 · C4_W3_1 의 접촉 1번은 낮은 물체가 아니라 **선반 `SM_ShelfSet_01a9` 에 머리가 들어간 것**.
- RTF 0.50~0.70 으로 E40 (0.82~0.93) 보다 낮음, 원인 확인 중 (README). E42 (아래 빠진 기록) 가 이 RTF 를 본 것으로 추정.
- 그림·영상: `int4/slam_records/E41_low_cost/compare_C4_path.png` · `compare_C4_path_zoom.png` (lowcost 에만 있음, v3 에 없음), `~/ares_logs/day_1217/E41_low_cost/compare_C4_path.png`, **`~/ares_logs/day_1217/E41_low_cost/compare_C4.mp4`** (3칸 나란히, 의자 근처 0.5배), 주행마다 `<실행>/W*_C*_1/isaac.mp4` · `web.mp4`.
- 커밋 (lowcost): `8efd4dc4` feat(dwa) 낮은 장애물 비용, `0389c3f0` docs(E41), `8bc5b824` docs(E41) 접촉 자리 정정.

---

### E43 · 선반 다리에 머리가 걸리는 원인 조사

| 항목 | 내용 |
|---|---|
| 날짜 | 12/17 오전 (코드 변경 없음 · 시뮬 없음) |
| 목적 | Go2 머리 · 턱이 선반에 걸리는 원인: DWA 몸 모양 계산, 접촉 순간의 장애물 점, 고칠 방법 후보 |
| 바꾼 것 | 없음 (코드 읽기 + E41 trace.csv 분석) |
| 설정 | 코드 `0389c3f0` 기준 `go2_local_controller.py`, Go2 충돌 모양은 `go2_description.urdf` 값 (Isaac go2.usd 와 같은지는 확인 안 함) |
| 출처 | `int4/slam_records/E43_shelf_head/README.md` (lowcost), `~/ares_logs/day_1217/E43_shelf_head/README.md` |

- 코드: 충돌 검사는 방향마다 앞 0.15~2.4 m, 반폭 0.25 m 띠만 (앞뒤 길이 · 머리 돌출 · 회전 때 쓸림 없음). 라이다 0.32 m 보다 가까운 점 버림. 깊이는 몸 중심 0.54 m 안 앞이 안 보임. `align_scale = max(0.28, cos θ)` → 90° 옆으로 돌 때도 전진 0.28 배.
- 몸: 머리 앞 끝 **0.34 m**, 회전 반경 (머리 모서리) 0.345 m. A* 부풀리기 0.25 m 보다 머리가 0.09 m 더 나옴.

| 주행 | 시각 | 방향 | 회전 / 전진 | 머리 끝이 선반 앞면을 넘은 길이 |
|---|---|---|---|---|
| E41 C4_W0_1 | 12.8~13.2 s | −123° → −145° | −0.95 rad/s / 0.26 m/s | 1.5~8 cm |
| E41 C4_W3_1 | 11.2 s | −123° | −0.97 rad/s / 0.25 m/s | 3 cm |

- 12/16 전체 주행 5개 (`version2_20261216_*`) 는 같은 검사로 0번 (0.3 s 간격이라 짧은 접촉은 놓칠 수 있음).
- **결론**: "못 본 문제보다 몸 모양 · 회전 방식 문제". 후보 A (큰 회전 > 60° 중 앞 0.45 m 안 점이면 전진 0) 를 E44 로 시험. E (반폭 0.33) 비추천 (E40 V0 근거). B · C (회전 범위 검사, 직사각 몸 모양) 는 남은 일.
- 그림·영상: README 그림 없음 (없음). 접촉 장면은 `~/ares_logs/day_1217/E41_low_cost/C4_W0_1/W0_C4_1/isaac.mp4` (12.8~13.2 s).
- 커밋 (lowcost): `040d7b00` docs(E43, E44).

---

### 12/16 의자 영상 (C4 · C1 예전 설정 vs 새 설정)

| 항목 | 내용 |
|---|---|
| 날짜 | 12/16 20:03~20:07 |
| 목적 | 발표용으로 의자 장면 전후를 한 화면에 |
| 바꾼 것 | 설정만: 예전 = `dwa {}` (ARES_DWA 없음 → 컨트롤러 안 기본, 반폭 0.33 · 깊이 기억 0), 새 = `{"half_width": 0.25, "depth_memory": 8.0}` (controller.log 에서 확인) |
| 설정 | 코스 도구, 화면 + 녹화, C4 · C1 1번씩. RTF 점검 예전 0.7 / 새 0.69 · 0.7 ("RTF 0.75 미만: 그래도 진행") |
| 출처 | `~/ares_logs/day_1216/chair_video/` (예전), `~/ares_logs/day_1216/chair_video2/` (새, `m.csv` 에 두 번 모두) |

| 실행 (m.csv) | 도착 [s] | 가구 상자 들어감 (번 / 초, 이름) | 장애물 최소 [m] | 기울기 최대 | 옆걸음 % | 뒤로 % | RTF |
|---|---|---|---|---|---|---|---|
| 예전 C4 | 18.4 | **2 / 3.8 s, SM_Chair_01a7** | **0.07** | **21.3°** | 25.3 | 7.7 | 0.67 |
| 새 C4 | **14.8** | **0** | **0.26** | **10.6°** | 13.7 | 0.0 | 0.67 |
| 새 C1 | 26.0 | 0 | 0.6 | 10.6° | 0.0 | 0.0 | 0.65 |
| 예전 C1 | — (중단: 벽시계 시간 초과 · 노드 꺼짐) | | | | | | |

- **결론**: v3 기본값 (반폭 0.25 + 기억 8 s) 의 효과를 보여 주는 대표 영상. 1번씩이라 수치 비교 근거는 E36 · E40.
- 그림·영상: **`~/ares_logs/day_1216/chair_video2/chair_C4_before_after.mp4`** (35.2 s), `chair_video/chair_C4_1/isaac.mp4`, `chair_video2/chair_C4_1/isaac.mp4`, `chair_video2/chair_C1_1/isaac.mp4`. 예전 C1 영상은 10.7 s 로 중단본.
- 커밋: 별도 없음 (설정 = `c196d62b`).

## 5. 걷기 · 자세 (stand-mode)

> 🎬 영상: [`docs-videos-walk`](https://github.com/qownsdud/ares/releases/tag/docs-videos-walk) (30개) · 대표 영상: [`docs-videos-highlights`](https://github.com/qownsdud/ares/releases/tag/docs-videos-highlights)

**왜 이렇게 골랐나 (요약)**
- 걷는 정책은 mixed_74k 유지 (E34: 팀원 rough_fast 는 임무에서 9번 넘어짐).
- 멈출 때 기본 자세 고정 (freeze) 은 몸이 약 13 cm 출렁이고 10° 숙임 → **정책에 속도 0 (policy)** 을 기본으로 (12/16, main 반영).

### E34 · 걷는 정책 비교: mixed_74k ↔ 팀원 flat_sprint · rough_fast

| 항목 | 내용 |
|---|---|
| 날짜 | 12/14 ~ 12/15 |
| 목적 | 팀원 정책 둘이 지금 정책 (mixed_74k) 보다 나은지 |
| 바꾼 것 | `sim_2robots.py --policy`, 연결부 `int4/walk_policy.py` (정책 파일은 `~/ares_policies`, 저장소에 없음) |
| 설정 | 걸음 시험 `int4/tools/gait_test.py` 정책마다 1번, 임무 `--stack full` 배치 3가지 × 1번 |
| 출처 | `personal/backup/20261215/feature/policy-compare` 의 `int4/slam_records/E34_policy/README.md` (version3 에는 없음) |

| 실제 값 | mixed_74k | flat_sprint | rough_fast |
|---|---|---|---|
| 제자리 회전 0.5 / 1.0 rad/s | 0.48 / 0.99 | 0.02 / 0.00 | 0.45 / 0.87 |
| 옆걸음 때 최대 roll / pitch | 2.7 / 4.3° | 4.5 / 2.5° | 21 / 19° |
| 출발 5번 중 최대 기울기 | 6.9° | 4.2° | 28.5° |
| 잔해 6.5 m 통과 | 5/5 | 0/5 | 4/5 |
| 정책 시간 (관측 포함) | 0.8 ms | 0.3 ms | 1.3 ms |

| 임무 (배치 1 / 2 / 3) | mixed_74k | rough_fast |
|---|---|---|
| 찾음 | 2/3 · 3/3 · 3/3 | 3/3 · **0/3** · 3/3 |
| 넘어짐 | 0 · 0 · 0 | **7 · 1 · 1** |
| 못 본 곳 [m²] | 0.6 · 3.1 · 2.6 | **105.6 · 110.3** · 0.8 |

- **결론: 폐기 (mixed_74k 유지).** flat_sprint 는 몸 높이 0.15 m 로 기어가고 제자리 회전을 못 함, 잔해 0/5. rough_fast 는 옆걸음 · 출발 정지에서 크게 흔들리고 임무에서 합 9번 넘어짐.
- README 한계: 1번씩이라 작은 차이는 믿을 수 없음. 병원 바닥 마찰 0.5 가 팀원 학습 (0.85 안팎) 보다 미끄러움. mixed_74k 는 멈추면 자세를 고정하는 방식 (→ 12/16 stand-mode 에서 policy 로 바꿈).
- 영상: README 링크는 Release `policy-20261214` (`04_gait_mixed74k_vs_rough_fast.mp4` 등). 이 PC 사본은 찾지 못함.
- 커밋: `b68fe74b` feat 걷는 정책 고르기 --policy, `bbf4aa04` docs E34 결과.

---

### 12/11 걸음 설정 비교 (gait) — 참고

| 항목 | 내용 |
|---|---|
| 날짜 | 12/11 |
| 목적 | Go2 에셋 (urdf / isaaclab) · 구동기 (pd / dcmotor) · 힘 상한 (original / train) 조합별 걷기 · 넘어짐 |
| 출처 | `~/ares_logs/gait/all_runs.txt`, `~/ares_logs/friction_check/abcd.txt` |

| 조합 | 브리지 넘어짐 | 직진 vx (명령 0.5 추정) | 직진 z_mean |
|---|---|---|---|
| urdf_pd_orig | 0 | 0.245 | 0.283 |
| urdf_pd_train | 0 | 0.246 | 0.283 |
| urdf_dcmotor | 0 | 0.486 | 0.277 |
| isaaclab_pd_orig | 2 | 0.405 | 0.368 |
| isaaclab_pd_train | 2 | 0.406 | 0.368 |
| isaaclab_dcmotor | 1 | 0.37 | 0.286 |

- **결론**: 커밋 `e1520d86` "두 대 브리지 기본 actuator 를 pd 로 되돌림 (DCMotor 는 회전 · 서 있기가 불안정)". 이후 RL 정책 (`mixed_74k`) 으로 바뀌어 지금 시연과는 직접 관계 적음. friction_check: 발 · 바닥 모두 PhysX 기본 0.5 / 0.5, A 넘어짐 0, 평균 vx 0.847 (A.json). 영상 없음 (없음).


---

### 12/16 stand-mode · 멈춰 있을 때 자세 (freeze vs policy)

| 항목 | 내용 |
|---|---|
| 날짜 | 12/16 17:07~17:21 |
| 목적 | 멈출 때 몸이 주저앉고 출렁이는 문제 ("팔굽혀펴기 자세" 로 보이는 것으로 추정 — 기록에 이 말은 없음, 앞으로 숙인 pitch +10° 와 몸 0.26 m 로 내려앉은 모양에서 짐작) 를 재고, 정책에 속도 0 을 계속 주는 방식과 비교 |
| 바꾼 것 | 시뮬 `--stand-mode freeze|policy`. freeze = 멈추고 0.3 s 뒤 기본 자세 고정 (원래), policy = 정책을 계속 돌리며 속도 0 |
| 설정 | `~/ares_logs/day_1216/stand/stand_test.py`: 빈 바닥 + Go2 1대, `sim_2robots.py` 의 Robot 클래스 그대로, KP 25 · KD 0.5. 구간: 0-3 서기, 3-9 1.0 m/s, 9-17 멈춤, 17-23 0.4 m/s, 23-31 멈춤, 31-61 제자리 30 s. 변형 cur (freeze) · pol · code_policy (코드의 policy 모드). + C4 코스 1번 (`c4/`), 전체 임무 1번 (`cand_policy/`) |
| 출처 | `~/ares_logs/day_1216/stand/` (stand.csv, stand_code_policy.csv, c4/metrics.json · report3.json, cand_policy/), 커밋 메시지 |

**멈춤 구간 몸 높이 · 기울기 (stand.csv, 이 정리에서 계산)**

| 변형 | 걷는 중 끝 3 s 평균 z [m] | 멈춤 (9-17 s) z 최소~최대 | 멈춤 z 흔들림 폭 | 멈춤 끝 z [m] | 멈춤 pitch 최대 | 제자리 30 s z |
|---|---|---|---|---|---|---|
| cur (freeze) | 0.3616 | 0.2384~0.3682 | **0.1298** | **0.2558** | **+10.18°** | 0.2561~0.2576 (pitch 5.40~5.59°) |
| pol | 0.3622 | 0.3494~0.3674 | **0.0180** | **0.3518** | −1.95° (−6.49~−1.95) | 0.3520~0.3530 |
| code_policy | 0.3622 | 0.3494~0.3674 | 0.0180 | 0.3518 | −1.95° | 0.3520~0.3530 |

- 둘째 멈춤 (23-31 s) 도 같은 꼴: cur 폭 0.1319, 끝 0.2576, pitch 최대 10.00° / pol 폭 0.0190, 끝 0.3521. 넘어짐 0 (`run.log`: `[STAND] cur 끝, 넘어짐 0`, `pol 끝, 넘어짐 0`, `code_policy 끝, 넘어짐 0`).
- 이전 정리의 "몸 0.36 → 0.257 m, 약 13 cm 출렁임, +10° pitch / policy 1.8 cm, 높이 0.353" 와 같은 값이 위 계산에서 나옴 (0.3616 → 0.2558/0.2576, 폭 0.1298, 10.18°, 0.0180, 0.3518~0.3530). `sim_2robots.py` 도움말은 "약 10 cm 주저앉고 출렁임" 이라고 적음.
- C4 1번 (policy, 반폭 0.25 · 기억 8): 도착 19.2 s, 받침 올라탐 0, 기울기 13.3°, 몸–받침 0.172 m, 문틀 0.21 m, 되돌기 0, A* 못 찾음 0, RTF 점검 0.84 / 0.84 (`c4/metrics.json`, `report3.json`).
- **후보 확인 정지 (전체 임무) 중 robot1 몸 높이 (trace.csv, 이 정리에서 계산: 속도 < 0.03 · 명령 0 인 틱 / 걷기 vx > 0.3 인 틱)**

| 기록 | 모드 | 정지 z 최소 / 가운데 / 최대 | 걷기 z 가운데 |
|---|---|---|---|
| `stand/cand_policy` | policy | 0.32 / 0.337 / 0.35 | 0.329 |
| `stand_pose_check` | policy (`~/workspace/ares`) | 0.329 / 0.339 / 0.351 | 0.329 |
| `stand_pose_check2` | policy | 0.331 / 0.34 / 0.349 | 0.329 |
| `v3check` | freeze (v3, 옵션 없음) | 0.266 / 0.266 / 0.266 | (걷기 틱 없음) |
| `main_check` | freeze (그때 main) | 0.235 / 0.266 / 0.344 | 0.33 |

  (기록마다 다름) 이전 정리 값 "policy 0.331–0.337 vs 걷기 0.329, freeze 0.266–0.279" 는 위 파일들로 0.331~0.340 / 0.266 까지는 확인되지만, freeze 0.279 는 어느 파일에서 왔는지 찾지 못함 — 0.279 는 `stand_pose_check2` 의 걷기 최소 z 와 같은 값이라 혼동 가능성 (추정).
- **결론: 채택 — policy 를 기본으로**. freeze 는 멈출 때마다 약 13 cm 출렁이며 앞으로 10° 숙임, policy 는 1.8 cm 로 걷는 높이 유지, 넘어짐 0. 기본값 흐름: `991657f1`/`ef8e1966` 옵션 추가 (기본 freeze) → `643ef75b` (thermal 브랜치 기본 policy) · `25ac1fee` (follow-view) → `85bd6ee4` (fix/stand-pose) → main `f224287c` "멈추는 동작 수정". **v3 에는 옵션 자체가 없음 (= freeze 동작)**, main · lowcost 는 기본 policy.
- 그림·영상: `~/ares_logs/day_1216/stand/stand_bounce.png`, **`~/ares_logs/day_1216/stand/cur.mp4`** (freeze), `pol.mp4`, `code_policy.mp4`, `c4/policy_C4_1/isaac.mp4`, `cand_policy/isaac.mp4` (213 s).
- 커밋: `991657f1` / `ef8e1966` feat(sim) --stand-mode (기본 freeze), `00987340` / `02b99542` chore(course) 계획 stand_mode, `643ef75b` feat(thermal) 기본 policy, `25ac1fee` feat(sim) 기본 policy, `85bd6ee4` fix(sim) 주저앉지 않게, `f224287c` fix(sim) 멈추는 동작 수정 (main).

## 6. YOLO · 사람 위치

> 🎬 영상: [`docs-videos-yolo`](https://github.com/qownsdud/ares/releases/tag/docs-videos-yolo) (3개) · 대표 영상: [`docs-videos-highlights`](https://github.com/qownsdud/ares/releases/tag/docs-videos-highlights)

**왜 이렇게 골랐나 (요약)**
- 누운 사람은 기본 가중치로 거의 못 찾음 (24/214) → 미세조정 계열 (E16, E28: 새 자리 mAP50 0.22 → 0.72).
- confidence 0.35 유지 (E37). 사람 좌표는 지금 방법 유지 (E29, 평균 0.18 m). 돌아가는 머리 카메라는 RTF 때문에 폐기 (E22).

### E16 · 누운 조난자와 미세조정 YOLO

- **날짜**: 2026-12-13 (커밋 19:40 ~ 20:46)
- **목적**: test1 이 추가한 누운 자세 · 미세조정 가중치(36b0a7d)로 누운 사람을 찾는지. 그때까지는 늘 서 있는 사람 · 기본 가중치였다.
- **바꾼 것**: `sim_2robots.py --people "x,y,방향[,stand|side|prone]"`. test1 의 자세 이름이 **서로 바뀌어 있던 것**(rotX 90 = 엎드림, rotY 90 = 옆으로 누움)을 바로잡고, 옆으로 누운 사람이 팔 하나로 서서 0.9 m 떠 있던 것을 팔을 접어 바닥에 닿게 함. `--yolo finetuned`, `--imgsz` 옵션. 보급로봇은 사람 1.5 m 안에서 8초 못 나아가면 거기서 전달 (`mission_bridge.py`).
- **설정**: 실험 1 `--slam shadow --imgsz 640`, 배치 A · B (서기 · 옆 · 엎드림 1명씩). 실험 2 `pair.py`: 카메라 녹화 2번 (1,084 프레임) 을 두 가중치에 모두 넣음, 신뢰도 0.35.
- **핵심 수치** (실험 2, 보이는 사람을 잡은 비율)

| | 기본 416 | 기본 640 | 미세조정 416 | 미세조정 640 |
|---|---|---|---|---|
| 서 있음 | 107/186 | 169/186 | 175/186 | 176/186 |
| 옆으로 누움 | 3/109 | 3/109 | 97/109 | 96/109 |
| 엎드림 | 5/105 | 21/105 | 93/105 | 97/105 |
| 사람에 맞지 않는 박스 (많아야) | 9 | 18 | 18 | 21 |
| 처리 시간 (CPU 2스레드, 중앙값) | 22 ms | 46 ms | 21 ms | 46 ms |

| 실험 1 | 기본 A | 기본 B | 기본 B2 | 미세조정 A | 미세조정 B | 미세조정 B2 |
|---|---|---|---|---|---|---|
| 찾은 사람 (자리 기준) | 3/3 (사진으로는 2/3) | 3/3 | 2/3 | 3/3 | 3/3 | 3/3 |
| 지원 | 3/3 | 1/3 | 2/2 | 3/3 | 3/3 | 3/3 |
| 임무 시간 | 178 s | 373 s | 184 s | 244 s | 203 s | 225 s |
| RTF 평균 | 0.87 | 0.87 | 0.88 | 0.86 | 0.87 | 0.87 |

- **결론**: **채택 (그 뒤 가중치는 바뀜).** "누운 사람은 기본 가중치로 거의 못 찾는다 (24/214). 미세조정을 쓰면 193/214." 추천 `--yolo finetuned --imgsz 640`, RTF 차이 없음. 당시 기본값은 `base` 로 둠 (가중치 파일이 브랜치에 없어서).
  - 이후 12/14 `2b15ba59` 에서 팀원이 다시 학습한 `recall` 가중치가 기본이 됨 (지금 `origin/version3` 기본: `--yolo recall`, `--imgsz 640`).
  - 보급로봇 "1.5 m 안 8초 → 그 자리 전달" 수정은 그 뒤 주행 10번에서 한 번도 일어나지 않아 효과 미확인 (README). `origin/version3` 의 `mission_bridge.py` 에는 이 동작이 없다 (`git grep` 으로 확인).
- **그림 · 영상**: `~/ares_media/int4night2/S6_three_poses.png`, `~/ares_media/int4night2/S6_yolo_boxes_by_pose.jpg`, `~/ares_media/int4night2/S6_body_projection_check.jpg`, `~/ares_media/int4night2/S6_finetuned_lying_full_run1.mp4`. 원본 기록 `~/ares_logs/int4slam/S6_base_A/` · `S6_base_B/` · `S6_base_B2/` · `S6_finetuned_A/` · `S6_finetuned_B/` · `S6_finetuned_B2/` · `S6_bag_A/` · `S6_bag_B/`, `~/ares_logs/int4slam/pair_A.csv`, `~/ares_logs/int4slam/pair_B.csv`
- **커밋**: `cf1921f2` feat(int4): 누운 사람 자세 (--people x,y,방향,자세), 미세조정 YOLO 고르기 (--yolo, --imgsz) · `7351ea61` fix(int4): 보급로봇이 사람 1.5 m 안에서 막히면 그 자리에서 전달 (주행에서 일어난 적은 아직 없음) · `6d97cfcc` docs(int4): E16 누운 사람 · 미세조정 YOLO, E17 무작위 자리 기록
- **출처**: `int4/slam_records/E16_people_yolo/README.md`, `metrics.json` (feature/int4-bench)

---

### E22 · 돌아가는 머리 카메라 (속도 시험에서 멈춤)

- **날짜**: 2026-12-13 (커밋 22:05)
- **목적**: 머리 위에서 좌우로 훑는 카메라로 사람을 더 일찍 찾을 수 있는지.
- **바꾼 것**: 로봇에 붙이지 않은 카메라를 프레임마다 robot1 위로 옮기고 좌우 85도를 9초에 한 번 왕복 (RGB 320x240, 시뮬 1초에 약 4장). qownsdud_home `poc_visual_hospital_fire.py` 참고 (합치지 않음).
- **설정**: 같은 코드, 시뮬만, 제자리 돌기 25초.
- **핵심 수치**

| 항목 | 값 |
|---|---|
| RTF 끔 → 켬 | 1.00 → 0.84 (0.16 떨어짐) |
| 정한 기준 | 0.05 |
| 전체 주행 | 0번 |

- **결론**: **폐기 (속도 기준에서 멈춤).** 사람을 더 잘 찾는지는 모름. E25 의 `--side head` (초당 3장, 작은 그림) 로 다시 해 봤지만 임무 RTF 0.74 로 기준 0.75 미달 → 쓰지 않음.
  - (기록마다 다름: 머리 카메라 켰을 때 RTF 0.84 — E22 (멈춰서 25초, 1.00 → 0.84) / "가만히 있을 때 0.84 → 0.89 로 올림", 임무 전체 0.74 — E25 (줄인 판). 조건이 다른 두 측정)
- **그림 · 영상**: (없음, README "영상도 없다"). 코드만 `int4/slam_records/E22_head_cam/head_cam.patch`, `head_people.py.txt` (feature/int4-bench)
- **커밋**: `3fa11f0f` docs(int4): E21 odom 시험 자료, E22 머리 카메라 속도 시험 기록
- **출처**: `int4/slam_records/E22_head_cam/README.md`, `metrics.json` (feature/int4-bench)

---

### E28 · YOLO 정량 평가 (작업 16)

- **날짜**: 2026-12-14 (커밋 00:28)
- **목적**: 미세조정 YOLO 가 학습 때 못 본 자리에서도 나은지.
- **바꾼 것**: 평가 그림 생성 `int4/tools/gen_val.py` (test1 `generate_go2_person_dataset.py` 를 고치지 않고 불러 자리 · 씨앗만 바꿈). 300장, 정답 박스 309개, 씨앗 20261214, 새 자리 8곳. 사람 없는 그림 220장.
- **설정**: imgsz 640, confidence 0.35, IoU 0.5. 미세조정 = `1213` 가중치 (issue #3 2-0 댓글 "E28 은 `1213` 가중치로 쟀음").
- **핵심 수치**

| 조건 | 사람 수 | 기본 yolo11n 재현율 / mAP50 / mAP50-95 | 미세조정 재현율 / mAP50 / mAP50-95 |
|---|---|---|---|
| 전체 | 309 | 0.17 / 0.22 / 0.13 | 0.66 / 0.72 / 0.39 |
| 서기 | 101 | 0.43 / 0.47 / 0.29 | 0.80 / 0.81 / 0.46 |
| 옆으로 누움 | 150 | 0.05 / 0.05 / 0.03 | 0.64 / 0.66 / 0.34 |
| 엎드림 · 바로 누움 | 58 | 0.03 / 0.02 / 0.02 | 0.48 / 0.36 / 0.10 |
| 5 m 넘음 (최대 6.2) | 73 | 0.11 / 0.07 / 0.04 | 0.56 / 0.54 / 0.25 |
| 거의 검정 (밝기 10 아래) | 118 | 0.07 / 0.05 / 0.03 | 0.47 / 0.48 / 0.20 |

| 항목 | 기본 | 미세조정 |
|---|---|---|
| 전체 정밀도 (오탐 박스) | 0.67 (25) | 0.82 (44) |
| imgsz 416 mAP50 | 0.17 | 0.68 |
| ultralytics val mAP50 | 0.226 | 0.717 |
| 사람 없는 그림에서 잘못 잡은 그림 (학습 자리 / 새 자리) | 1/114, 2/106 | 3/114, 3/106 |

(기록마다 다름: 재현율 — README · `yoloval/ev640.txt` 의 IoU 0.5 계산은 기본 0.17 · 미세조정 0.66 / 같은 파일의 ultralytics 대조는 기본 0.223 · 미세조정 0.651. 계산 방식이 다름. README 는 mAP50 만 같다고 적음)
- **결론**: **채택 (미세조정 계열 유지).** 처음 보는 자리에서도 mAP50 0.22 → 0.72. "배경을 외웠다" 는 추정은 사람 없는 그림 220장으로 확인해 **틀림** (학습 자리 3/114, 새 자리 3/106 로 같음).
  - 그 뒤 `recall` 가중치 (12/14) 로 같은 그림을 다시 잼: 커밋 `2b15ba59` 본문 "재현율 0.17 → 0.67, 정밀도 0.67 → 0.84" (기본 → recall), E37 의 conf 0.35 줄 재현율 0.673 · 정밀도 0.842.
- **그림 · 영상**: `int4/slam_records/E28_yolo/false.jpg` (feature/int4-bench), 사본 `~/ares_media/int4night2/E28_yolo_false.jpg`. 영상 (없음). 기록 `~/ares_logs/int4slam/yoloval/` (`ev640.txt`, `ev416.txt`, `val/`, `empty/`)
- **커밋**: `74739834` feat(int4): YOLO 정량 평가 도구, 지나침 지표는 실제로 보이는 사람만 잡은 것으로 셈 · `f0d64857` feat(int4): 벽 쪽 바뀐 횟수 지표, 사람 없는 검증 그림 · `77bc75cd` feat(int4): E28 YOLO 정량 평가
- **출처**: `int4/slam_records/E28_yolo/README.md`, `metrics.json` (feature/int4-bench), `~/ares_logs/int4slam/yoloval/ev640.txt`, issue #3

---

### E29 · 사람 좌표의 정확도 (작업 17)

- **날짜**: 2026-12-14 (커밋 02:43)
- **목적**: 후보 좌표 (`/victim/candidate`) 가 정답에서 얼마나 떨어져 있나, 0.5 m 넘는 것은 왜인가.
- **바꾼 것**: 코드 변경 없음 (다른 깊이 계산법을 오프라인 비교 `int4/tools/depth_fix.py`).
- **설정**: 밤 주행 전체 (E14 ~ E17, E19 ~ E21, E23, E25, E26, E27 씨앗 10개) 의 후보 173개. 2 m 넘게 떨어진 것과 선반 1개는 오탐으로 뺌. "몸까지" = 몸의 가장 가까운 곳, "몸 중심까지" = 누운 몸 가운데.
- **핵심 수치**

| 자세 | 수 | 몸까지 평균 | 중앙 | 최대 | 0.5 m 넘음 | 몸 중심까지 평균 / 최대 |
|---|---|---|---|---|---|---|
| 서기 | 139 | 0.19 | 0.15 | 1.39 | 9 | 0.19 / 1.39 |
| 옆으로 누움 | 14 | 0.11 | 0.11 | 0.25 | 0 | 0.25 / 0.72 |
| 엎드림 | 20 | 0.18 | 0.18 | 0.30 | 0 | 0.39 / 0.70 |
| 전체 | 173 | 0.18 | 0.15 | 1.39 | 9 (5%) | 0.22 / 1.39 |

| 0.5 m 넘은 원인 | 횟수 |
|---|---|
| 앞 물체 (또는 앞으로 뻗은 팔) 의 거리를 읽음 | 7 |
| 뒤 배경의 거리를 읽음 | 2 |
| 몸 중심과 발 위치 차이 · 로봇 위치 오차 | 0 · 0 |

| 깊이 계산 방법 | 홀수 씨앗 (고르기) | 짝수 씨앗 (확인) |
|---|---|---|
| 지금 (25%) | 0.35 | 0.30 |
| 중앙값 (50%) | 0.28 | 0.47 |
| 35% | 0.31 | 0.26 |

- **결론**: **지금 방법 유지 (바꾸는 안은 폐기).** 평균 0.18 m 로 물자 놓기 (0.8 m 앞 정차) 에 충분. 문제는 20번에 1번꼴로 앞 물체 거리를 읽는 것. 중앙값은 확인 자료에서 더 나빴고, 35% 는 확인 자료를 본 뒤 눈에 띈 값이라 근거 약함. `origin/version3` 의 `go2_hospital_person_mapper.py` 도 `np.percentile(valid, 25)` 그대로 (코드로 확인).
- **그림 · 영상**: `int4/slam_records/E29_position/wheelchair.jpg` (feature/int4-bench), 사본 `~/ares_media/int4night2/E29_wheelchair.jpg`. 영상 (없음)
- **커밋**: `7fa71d7f` docs(int4): E27 무작위 배치 10번, E29 사람 좌표 정확도 · `6ca02ef9` (depth_fix.py 포함)
- **출처**: `int4/slam_records/E29_position/README.md`, `metrics.json` (feature/int4-bench)

---

### E37 · YOLO confidence 기준 정하기 (12/15 밤)

- **날짜**: 2026-12-15 밤 ~ 12-16 새벽 (주행 00:23 ~ 03:01, 커밋 12-16 03:05)
- **목적**: `recall` 가중치 · imgsz 640 의 YOLO confidence 기준을 근거 있는 값으로 (지금 0.35).
- **바꾼 것**: `run.py --yolo-conf X` (launch `yolo_conf:=X`), 기본 0.35 그대로. 오프라인 도구 `int4/tools/eval_conf.py`.
- **설정**: 오프라인 = E28 평가 그림 (300장 · 309명, 사람 없는 220장), IoU 0.5. 주행 = 병원 전체, 사람 5명 배치 P1 · P2 · P3 × conf 0.35 / 0.20 / 0.10 = 9번, `--time-limit 1200`, 후보는 15 s 자동 지원. 찾음 = 관제 후보가 사람에서 1.2 m 안, 오탐 = 1.5 m 넘음.
- **기준이 걸리는 곳** (main `14ad6a9`): YOLO 박스 `--confidence` 0.35 → YOLO 확정 1.6 m 안 2번 → 관제 후보 (떨어져 본 횟수 ≥ 3, 그리고 (≥ 4, 또는 최고 conf ≥ 0.6 이고 2.5 s), 보낸 후보와 2.0 m 넘게).
- **핵심 수치**

| conf | 정밀도 | 재현율 | F2 | 오탐 박스 | 사람 없는 그림 오탐 | 엎드림 |
|---|---|---|---|---|---|---|
| 0.05 | 0.377 | 0.796 | 0.651 | 406 | 43.2% | 0.67 |
| 0.10 | 0.522 | 0.754 | 0.693 | 213 | 28.2% | 0.62 |
| 0.20 | 0.705 | 0.718 | 0.716 | 93 | 10.9% | 0.53 |
| 0.35 | 0.842 | 0.673 | 0.701 | 39 | 2.7% | 0.45 |
| 0.60 | 0.940 | 0.557 | 0.606 | 11 | 0.0% | 0.21 |

| 주행 (3 배치 합) | 찾은 사람 | 첫 · 마지막 발견 평균 [s] | YOLO 확정 (오탐) | 관제 후보 (오탐) | 정찰로봇 정지 % |
|---|---|---|---|---|---|
| 0.35 (지금) | 14 / 15 | 48 · 624 | 57 (42) | 36 (21) | 18.3 |
| 0.20 | 14 / 15 | 28 · 651 | 114 (99) | 62 (47) | 27.2 |
| 0.10 | 14 / 15 | 42 · 758 | 195 (179) | 115 (100) | 40.3 |

(기록마다 다름: "찾은 사람 14 / 15" — E37 README · issue #3 / 누운 사람 정답 자리를 발 → 몸 가운데 (0.9 m) 로 바꿔 다시 세면 conf 마다 15 / 15 — `~/ares_logs/day_1216/missed/recount.json` (P2 c0.10, P3 c0.20, P3 c0.35 가 4 → 5), `origin/version3` `int4/VERSION3.md` 6장 "E37 의 '14/15' 결론 고치기 (누운 사람은 발 기준이라, 몸 가운데 기준이면 15/15)". 아래 "E37 후속" 참고)
(기록마다 다름: 0.35 사람 없는 그림 오탐 2.7% — README / 3% — issue #3 2-1 댓글 (반올림). 정밀도 0.842 / 0.84 등도 같은 반올림 차이)
- **결론**: **채택: 0.35 유지.** 주행에서 찾는 사람 수가 같고 오탐 · 정지가 가장 적다. 그림 한 장 재현율 차이 (+0.05) 는 같은 사람을 여러 번 보는 임무에서 사라짐. 재현율 0.90 은 어떤 기준으로도 안 됨 (최대 0.80). 누운 · 어두운 사람은 기준보다 학습 데이터 쪽. 낮출 거면 후보 조건 (본 횟수 4 · conf 0.6) 도 함께 올려야 함.
- **그림 · 영상**: `int4/slam_records/E37_yolo_conf/conf_curves.png` (origin/version3), 사본 `~/ares_logs/night_1215/yolo/e37/conf_curves.png`. 영상 (없음). 기록 `~/ares_logs/night_1215/yolo/` (`run_P1_c0.10` ~ `run_P3_c0.35`, `eval.json`, `e37/conf_sweep_640.json`, `e37_sweep.txt`)
- **커밋**: `4a312f42` [tools] eval_conf.py: YOLO confidence 기준별 정밀도 · 재현율 · F1 · F2 · 사람 없는 그림 오탐 (E37) · `19566043` [people] --yolo-conf 옵션 (기본 0.35 그대로), launch 인자 yolo_conf · `2685c5e8` docs(E37): YOLO confidence 기준: 오프라인 conf 0.05~0.90, 주행 9번 → 0.35 유지 권장 · `a3682e56` docs(E37): 오탐 종류 숫자 고침 · `cfeb596b` Merge branch 'feature/yolo-conf' into version3
- **출처**: `int4/slam_records/E37_yolo_conf/README.md` (origin/version3), issue #3 2-0 ~ 2-3 댓글, `int4/VERSION3.md`

---

### E37 후속 (번호 없음, 12/16 오전) · 관제 후보 오탐 · 놓친 사람 다시 계산

- **날짜**: 2026-12-16 (파일 시각 10:39 ~ 10:43)
- **목적**: E37 0.35 주행 3번의 관제 후보 36개를 하나씩 보고, 오탐을 줄일 후보 조건과 "놓친 사람" 을 다시 확인.
- **바꾼 것**: 코드 변경 없음 (오프라인 계산만). **README 없음.** 스크립트와 결과 json 만 있음.
- **핵심 수치** (`~/ares_logs/day_1216/missed/recount.json`, 발 기준 → 몸 가운데 기준)

| 주행 | 발 기준 찾음 | 몸 가운데 기준 찾음 | 놓친 자세 (발 기준) |
|---|---|---|---|
| run_P2_c0.10 | 4 | 5 | prone |
| run_P3_c0.20 | 4 | 5 | side |
| run_P3_c0.35 | 4 | 5 | side |
| 나머지 6번 | 5 | 5 | - |

E37 README 가 "YOLO 확정 자체가 없음" 이라고 한 P3 의 옆으로 누운 사람 (-40.8, 8.7) 도 `missed_sim.json` 에는 run_P3_c0.35 에서 가까운 YOLO 확정 `[0.45, 2]` (conf, 본 횟수) 이 있다. (기록마다 다름: "YOLO 확정 자체가 없음" — E37 README / 가까운 확정 conf 0.45 · 2번 — `missed_sim.json`)

관제 후보 조건 다시 계산 (`~/ares_logs/day_1216/yolo_fp/methods.py` 출력, 0.35 주행 3번, 후보 36개 = 진짜 15, 오탐 21):

| 방법 | 관제 오탐 | 찾은 사람 |
|---|---|---|
| 지금 (0.35, 본 횟수 3 · 4, conf 0.6 + 2.5 s) | 21 | 15/15 |
| 최고 conf ≥ 0.6 필수 (기다림) | 13 | 15/15 |
| 최고 conf ≥ 0.6 그리고 본 횟수 ≥ 5 | 8 | 14/15 |
| 본 횟수 ≥ 8 | 6 | 14/15 |
| YOLO conf 0.55 (추정) | 6 | 14/15 |

오탐 21개 종류 (`yolo_fp/cands.json` 의 `what`, 몸 가운데 기준): 가구 아님 (벽 · 바닥 · 빛?) 8, 휠체어 5 (WheelChair_01a 3 · BurnedWheelchair_EastWing 2), 선반 2, 카트 2, 의자 1, "사람 근처 1.8 ~ 2.8 m (좌표 틀림?)" 3.
(기록마다 다름: 0.35 오탐 종류 — E37 README "가구 아님 9, 휠체어 6, 카트 2, 선반 3, 의자 1" (발 기준 · 가장 가까운 가구) / cands.json 위 값 (몸 가운데 기준, "사람 근처" 3 을 따로 셈))
- **결론**: **보류.** "최고 conf ≥ 0.6 필수" 는 오탐 21 → 13 에 찾은 사람 15/15 지만, 진짜 후보 2개가 늦게 가고 그 시각은 기록이 없어 모름 (출력 메모). 후보 조건은 `origin/version3` 에서 바뀌지 않음 (`--min-conf 0.6`, `--min-hits 4`, `--merge 2.0`).
- **그림 · 영상**: `~/ares_logs/day_1216/yolo_fp/thumbs_fp.png`, `~/ares_logs/day_1216/yolo_fp/thumbs_true.png`, `~/ares_logs/day_1216/yolo_fp/popup_sheet.png`. 영상 (없음)
- **커밋**: (없음, 저장소에 넣지 않음)
- **출처**: `~/ares_logs/day_1216/missed/` (`recount.py/json`, `missed_sim.py/json`, `recall_split.py/json`), `~/ares_logs/day_1216/yolo_fp/` (`fp_table.py`, `methods.py`, `cands.json`), `int4/VERSION3.md` 6장 (origin/version3)


## 7. 열화상

> 🎬 영상: [`docs-videos-thermal`](https://github.com/qownsdud/ares/releases/tag/docs-videos-thermal) (9개) · 대표 영상: [`docs-videos-highlights`](https://github.com/qownsdud/ares/releases/tag/docs-videos-highlights)

**왜 이렇게 골랐나 (요약)**
- 합성 열화상은 시뮬 정답 사람 위치로 칠한 것이라 "성능 상한값". 불 방출점 전체 구름 (약 2 MB/메시지) 을 고정 300점 (약 15 kB) 으로 바꿔 RTF 0.44 → 0.53.
- 시연은 main 의 팀원 통합본 (`--thermal-source`). 우리 `feature/thermal` 은 main 에 합쳐지지 않았다.

### 12/16 열화상 비교 (합성 열화상 `--thermal` · WispyFire `--wispy-fire`)

| 항목 | 내용 |
|---|---|
| 날짜 | 12/16 16:47~18:04 |
| 목적 | 팀원 test1 의 합성 열화상 · WispyFire 를 우리 스택 (version3) 에 옵션으로 붙이고, 사람 열 확인 (pass / fail / hold) 과 RTF 를 잼 |
| 바꾼 것 | thermal 브랜치: `--thermal` (시뮬이 사람 위치 → 열화상 노드 → 웹 · 열 확인 기록, 후보는 거르지 않음), `--thermal-gate` (pass 만 웹으로), `--wispy-fire` (우리 불 자리에 WispyFire 3개, 불꽃 점 · 온도를 열화상 노드로). 불꽃 점을 **고정 300점** 으로 (`9172e38c`, "2 MB → 15 kB") |
| 설정 | 전체 임무 짧게 (벽시계 한도), 화면 띄움. check5 = `--thermal` (`d69f3510`), check5_fire = `--thermal --wispy-fire` (`6089abfc`, 고정 점 전), cmp/a = `--thermal --wispy-fire` (`9172e38c`, 고정 300점) |
| 출처 | `~/ares_logs/day_1216/thermal/` (check5, check5_fire, cmp/a, `cmp_table.py`), `int4/THERMAL.md` (thermal), 커밋 메시지 |

**`cmp_table.py` 를 그대로 돌린 결과 (이 정리에서 실행, 읽기만)**

| 실행 | RTF 가운데 (최소) | 시뮬 초 | 박스 | pass / fail / hold (hold: 가장자리 / 프레임 없음) | 사람 보인 기록 줄 | 불 보인 기록 줄 | 장당 ms |
|---|---|---|---|---|---|---|---|
| check5 (`--thermal`) | **0.61** (0.58) | 211 | 115 | **71 / 8 / 36** (31 / 5) | 14 | 0 | — |
| check5_fire (+ wispy, 고정 점 전) | **0.44** (0.42) | 151 | 24 | 1 / 7 / 16 (5 / 11) | 1 | 0 | — |
| cmp/a (+ wispy, 고정 300점) | **0.53** (0.5) | 120 | 10 | 5 / 3 / 2 (2 / 0) | 3 | 4 | 3 |

- 시작 10 s RTF 점검 (`rtf10.txt`): check5 0.74, check5_fire 0.56, cmp/a 0.65.
- 열화상 노드 로그 예: check5 `person=1571 fire=0`, cmp/a `[THERMAL-COST] 장당 3 ms (최근 30 장), RGB 810 장 중 810 장 처리`. 시뮬 로그 `[WISPY] 열화상용 고정 불 (3, 300, 4) 온도 0.21~1.54`.
- (기록마다 다름 / 확인 못 함) 고정 전 불꽃 점 "약 45,180 점, 메시지당 약 2 MB" 중 **2 MB → 15 kB 는 커밋 `9172e38c` 메시지에만** 있고, **45,180 점은 어느 로그에서도 찾지 못함**.
- check5_fire 에서 hold 의 11/16 이 "프레임 없음" (`no_frame`) — RTF 0.44 에서 열화상 프레임이 늦게 온 것으로 추정.
- **결론: 보류 (옵션, 기본 끔)**. 열화상은 시뮬 정답 사람 위치로 칠한 합성이라 `--thermal-gate` 결과는 "성능 상한값" (THERMAL.md). 고정 300점으로 RTF 0.44 → 0.53 회복. 시연은 main 의 통합본 (`--thermal-source`, 아래) 을 씀 — thermal 브랜치의 `--thermal` 은 main 에 합쳐지지 않음.
- 그림·영상: `~/ares_logs/day_1216/thermal/check5/web_cand1.png` ~ `web_cand3.png` · `web_end.png`, **`~/ares_logs/day_1216/thermal/cmp/a/isaac.mp4`** (223 s), `check5/isaac.mp4` (343 s), `check5_fire/isaac.mp4` (343 s). 열화상 화면 자체의 녹화는 없음 (isaac.mp4 는 Isaac 화면, 추정: `webframes/` 에 웹 캡처).
- 커밋 (thermal): `3414b54e` test1 열화상 스크립트 6개, `2d897368` 관제 웹 RGB / 열화상 나란히, `4588bfd6` --thermal · --thermal-gate, `d69f3510` docs 자세 모델, `278ca1d4` WispyFire 스크립트 3개, `170eb124` --wispy-fire, `6089abfc` docs --wispy-fire, `9172e38c` 고정 300점 · 노드 감싸기, `643ef75b` 기본 stand-mode policy.

---

### 12/16 WispyFire 병원 렌더 확인

| 항목 | 내용 |
|---|---|
| 날짜 | 12/16 17:3x~18:04 |
| 목적 | WispyFire 불꽃이 병원 장면 안에서 Isaac 화면 (RGB) 에 실제로 그려지는지 |
| 설정 | `wispy_empty` (빈 바닥 + WispyFire 하나, test1 값 그대로), `t1_wispy` (test1 `run_go2_hospital_mapping.py --wispy-fire-test` 를 고치지 않고 띄워 화면만 녹화), `wispy_hosp2~5` (우리 시뮬 `--no-people --view fix:... --wispy-fire`, 로비 불 쪽 고정 시점) |
| 출처 | `~/ares_logs/day_1216/thermal/wispy_*`, `t1_wispy/` sim.log · run.out |

- 로그에서 보이는 것: `[WISPY] 우리 Flow 파이프라인 지움, maxBlocks 12288` (hosp2~4), hosp5 에는 이 줄이 없고 `[FIRE] Level3FlowFire: {'enabled': True, 'zones': 0, 'emitters': 0}`. hosp3 · hosp4 는 `sim exited (-15)` (중간에 끔). RTF (cmp_table): hosp2 0.74, hosp3 0.61, hosp4 0.59, hosp5 0.57.
- **렌더 되었는지 판정한 글 기록은 없음 → 빠진 기록.** 영상을 눈으로 봐야 함. hosp 시리즈가 시점 · 파이프라인 설정을 바꿔 가며 4번 다시 돈 점으로 보아 "병원 안에서 불꽃이 안 보이는 문제" 를 겪은 것으로 추정.
- main 통합본 문서 (`docs/열화상_통합실행.md`, main `8c946b2b`; `4af241fc` 에서는 저장소 맨 위 `열화상_통합실행.md`): "일부 RGB 프레임에서 Flow 불꽃이 약해지거나 사라져도 방출점이 활성 상태이면 합성 열화상은 계속 표시됩니다."
- 영상: **`~/ares_logs/day_1216/thermal/wispy_hosp5/hosp.mp4`** (19.7 s), `wispy_empty/wispy_empty.mp4` (6.3 s), `t1_wispy/t1_fix.mp4` (20.0 s), `t1_wispy/t1.mp4`.
- 커밋: `278ca1d4`, `170eb124` (thermal).

## 8. 두 PC · 웹 · 실행

> 🎬 영상: [`docs-videos-run`](https://github.com/qownsdud/ares/releases/tag/docs-videos-run) (6개) · 대표 영상: [`docs-videos-highlights`](https://github.com/qownsdud/ares/releases/tag/docs-videos-highlights)

**왜 이렇게 골랐나 (요약)**
- 카메라를 쓰는 노드는 모두 시뮬 PC (PC A) 에 둔다 (E19). launch 로 실행 (E23). 새로 받은 폴더에서 문서만 보고 실행 가능 (E18).
- 12/16 실제 노트북 두 대 유선 연결 확인. 열화상 · 따라가는 창 포함 PC A RTF 는 0.47 (가장 낮을 때 0.33).

### E18 · 새로 받아서 문서만 보고 실행하기

- **날짜**: 2026-12-13 (커밋 20:54)
- **목적**: 처음 받는 사람이 `RUN_INT4.md` 순서만으로 실행할 수 있는지.
- **바꾼 것**: `RUN_INT4.md` 설치 순서 · apt 목록, YOLO 설치 줄에 `pyyaml`, 폴더 이름이 박힌 명령을 저장소 기준으로, README 에서 RUN_INT4.md 연결.
- **설정**: 빈 폴더 `~/repro_test` (README 에 적힌 폴더, 지금은 지워져 없음) 에 받아 `colcon build`, 웹 빌드, `--stack full`.
- **핵심 수치**

| 항목 | 값 |
|---|---|
| 빌드 · 전체 실행 | 됨 (출동 → 후보 → 지원, 시뮬 약 180초, 오류 0) |
| 막힌 곳 | 6가지 (`No module named 'yaml'`, 설치 목록 없음, `python3-venv` 없음, 폴더 이름 고정 명령, 켜자마자 출동 "준비 안 됨", README 안내 없음) |

(기록마다 다름: 시뮬 "약 180초" — README / `sim_seconds_checked: 181` — metrics.json)
- **결론**: **채택.** 새로 받은 폴더에서 된다. 다른 PC 에서의 apt · Isaac Sim 설치, 첫 재질 컴파일 (약 4분) 은 시험 못 함.
- **그림 · 영상**: (없음). 기록 `~/ares_logs/int4slam/S7_repro/`, `~/ares_logs/int4slam/repro_build.txt`, `~/repro_test/` (없음)
- **커밋**: `ca2b0aba` docs(int4): 새로 받아 실행하는 순서 정리 (E18), PC 두 대로 나누기 준비 (E19, MULTI_PC.md)
- **출처**: `int4/slam_records/E18_repro/README.md`, `metrics.json` (feature/int4-bench)

---

### E19 · PC 두 대처럼 나눠 실행

- **날짜**: 2026-12-13 (커밋 20:54)
- **목적**: 노드를 두 묶음으로 나눠도 임무가 되는지, PC 사이를 넘는 데이터 양.
- **바꾼 것**: `run.py --only` (커밋 `aac04966` 에서 추가).
- **설정**: 한 PC 에서 두 묶음. A = sim, filter, mapper, controller, people / B = planner, bridge, nav, slam, web. 배치 A, `--slam on`, 기본 YOLO, 녹화 중.
- **핵심 수치**

| 항목 | 값 |
|---|---|
| 결과 | 완료, 3/3, 잘못 찾음 0, 지원 3/3, 284초, 넘어짐 0, 끼임 0 |
| RTF 평균 (최저) | 0.85 (0.73) |
| SLAM 위치 오차 평균 / 최대 | 0.023 / 0.109 m |
| PC 사이 양: 추천 구성 / 매퍼 · DWA 를 B 로 / sim 만 A | 1.7 MB/s / 6.7 MB/s / 4.5 MB/s (metrics: 1.69 / 6.69 / 4.51) |

(기록마다 다름: 이 주행의 RTF 최저 0.73 — E19 README · metrics.json / 0.81 — E23 README 표 (네 주행을 `sim.log` 5초 평균 · 탐색 시작 뒤로 다시 계산))
(기록마다 다름: PC 사이 양 1.7 MB/s — E19 · feature/int4-bench `MULTI_PC.md` / 약 1.8 MB/s — origin/version3 `MULTI_PC.md` (12/15 실측 `~/ares_logs/multipc_20261215_180407_bw/bw_all.json`). 구성 (A 에 planner · bridge 포함 여부) 이 달라 같은 측정이 아님)
- **결론**: **채택.** 카메라를 쓰는 노드는 모두 시뮬 PC 에 둔다. 같은 PC 안이라 네트워크 지연 · 끊김은 시험 못 함.
- **그림 · 영상**: `~/ares_media/int4night2/S8_two_sessions_full_run1.mp4`. 원본 `~/ares_logs/int4slam/S8_split/isaac.mp4`
- **커밋**: `aac04966` feat(int4): robot1 광선 라이다를 기본값으로 (E13), 사람에게 충돌 모양, --slam on · --only 추가 · `ca2b0aba` docs(int4): ... (E19, MULTI_PC.md)
- **출처**: `int4/slam_records/E19_two_sessions/README.md`, `metrics.json` (feature/int4-bench), `int4/MULTI_PC.md` (두 브랜치)

---

### E21 · odom 오차 시험 준비: 관절 · IMU · 정답 위치 내보내기

- **날짜**: 2026-12-13 (커밋 22:05)
- **목적**: 실제 로봇처럼 관절 · IMU 로 위치를 추정할 때 쓸 자료 준비 (**추정기는 만들지 않음**).
- **바꾼 것**: 시뮬 옵션 `--state-topics` (기본 끔): `/robot1/joint_states` 200 Hz, `/robot1/imu` 200 Hz (잡음 · 치우침 없음), `/robot1/ground_truth` 50 Hz.
- **설정**: `run.py --sim "--headless --lidar2 ray --state-topics ..."`, 배치 A, `--slam shadow`, 녹화 1번.
- **핵심 수치**

| 항목 | 값 |
|---|---|
| 제자리 돌기 25초 RTF 끔 / 켬 | 1.00 / 1.00 (1.0 에서 막힘) |
| 녹화 주행 | 196초 완료, 3/3, 지원 3/3, 넘어짐 0, RTF 0.83 (녹화까지) |
| 녹화 크기 | 215초 분량, 68 MB (metrics: 67.9 MiB) |
| 관절 · IMU 메시지 | 43,108개, 간격 0.005초, 빠짐 · 겹침 없음 |
| 가속도 적분 속도 vs 정답 속도 | 0.008 m/s (표준편차) |

- **결론**: **보류 (자료만).** 추정기를 만들 자료로 쓸 수 있다. 실제처럼 하려면 IMU 잡음 · 치우침, 발 접촉이 더 필요.
- **그림 · 영상**: (없음). 기록 `~/ares_logs/int4slam/S10_state_bag/`, `~/ares_logs/int4slam/S10_state/`
- **커밋**: `81c1401c` feat(int4): 관절 · IMU · 정답 위치를 내는 옵션 --state-topics (기본 끔) · `3fa11f0f` docs(int4): E21 odom 시험 자료, E22 머리 카메라 속도 시험 기록
- **출처**: `int4/slam_records/E21_state_topics/README.md`, `metrics.json` (feature/int4-bench)

---

### E23 · launch 파일로 실행 (ares_bringup)

- **날짜**: 2026-12-13 (커밋 22:22)
- **목적**: 시연 · 제출은 `ros2 launch` 한 줄로, 실험은 `run.py` 로.
- **바꾼 것**: 노드 명령을 `int4/stack_cmds.py` 로 빼고 `run.py` 와 launch 가 함께 읽음. `src/ares_bringup/launch/` 의 robot_sim, control_center, full_mission. `int4/group.py` 가 묶음째 끔.
- **설정**: 배치 A, `--slam on`, 광선 라이다, 기본 YOLO.
- **핵심 수치**

| | 찾은 사람 | 잘못 찾음 | 지원 | 시간 | 넘어짐 / 끼임 | RTF (최저) |
|---|---|---|---|---|---|---|
| E14 run.py, 한 묶음 | 3/3 | 0 | 3/3 | 219초 | 0 / 0 | 0.87 (0.83) |
| full_mission.launch.py | 3/3 | 0 | 3/3 | 223초 | 0 / 0 | 0.87 (0.83) |
| E19 run.py --only, 두 묶음 (녹화) | 3/3 | 0 | 3/3 | 284초 | 0 / 0 | 0.85 (0.81) |
| robot_sim + control_center (녹화) | 3/3 | 0 | 3/3 | 235초 | 0 / 0 | 0.85 (0.79) |

| 시험 | 결과 |
|---|---|
| run.py 명령 비교 (인자 조합 216가지) | 모두 글자까지 같음 |
| full_mission Ctrl+C 한 번 | 프로세스 39개가 6초에 모두 꺼짐, 남은 것 0 |
| robot_sim / control_center Ctrl+C | 1.2초 / 1.6초 |
| filter 강제 종료 | 2초 뒤 다시 켜짐 |
| 두 묶음 SLAM 오차 최대 (평균) | 0.168 m (0.024), 한 묶음 0.092 m |

- **결론**: **채택.** 두 묶음 SLAM 오차가 기준 0.15 m 를 잠깐 넘음 (원인 안 봄). 시뮬레이터가 죽은 뒤 임무를 이어 가는지, `yolo:=finetuned` · `headless:=false` 전체 주행은 시험 안 함.
- **그림 · 영상**: `~/ares_media/int4night2/S12_launch_two_sessions.mp4`. 기록 `~/ares_logs/int4slam/S12_full/`, `S12_split/`, `S12_runpy/`, `S12_respawn/`
- **커밋**: `42415ea4` feat(int4): ares_bringup launch 파일 (robot_sim, control_center, full_mission) · `3b767746` docs(int4): launch 사용법과 E23 시험 기록
- **출처**: `int4/slam_records/E23_launch/README.md`, `metrics.json` (feature/int4-bench)

---

### 12/16 두 PC 실행 (유선, 열화상 · 따라가는 창 포함)

| 항목 | 내용 |
|---|---|
| 날짜 | 12/16 저녁 (PC A 기록 20:48 시작) |
| 목적 | 실제 노트북 2대 (PC A GPU / PC B 관제) 로 전체 임무 |
| 바꾼 것 | 12/15 `b6292945` multi-pc (launch `pc_a` / `pc_b`, `run.py --pc/--only`, heartbeat). 12/16 따라가는 창 `--view split` (`d294b000`, `c6e5453c` → main `d879522f`). 네트워크: 유선 PC A 10.10.0.2 / PC B 10.10.0.6 (USB 랜), `ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET`, `FASTRTPS_DEFAULT_PROFILES_FILE=~/.ros/fastdds_whitelist.xml` (127.0.0.1 + 10.10.0.1~8) |
| 설정 | PC A: `python3 int4/run.py --pc pc_a --thermal-source isaacpjt/scripts --sim "--bed-fire-seed 42 --view split"`, PC B: `ros2 launch ares_bringup pc_b.launch.py` |
| 출처 | `~/ares_logs/day_1216/내일_두PC_실행순서.md`, `~/ares_logs/day_1216/pc_a_views/` (heartbeat.log, sim.log, bridge.log), `int4/MULTI_PC.md` (v3) |

| 항목 | 값 |
|---|---|
| heartbeat | `상대 pc_b 연결됨` → 끝에 `[ERROR] 상대 pc_b heartbeat 가 1.5 s 넘게 없음` 1번 (끌 때) |
| 시뮬 | t=1054 s 까지, 넘어짐 0 |
| RTF (sim.log 210줄, 이 정리에서 계산) | 최소 0.33 · 가운데 0.47 · 최대 0.49 |
| 관제 후보 (bridge.log `후보`) | 9 |
| PC 사이 양 (12/15 한 PC 실측, MULTI_PC.md) | 약 1.8 MB/s (14 Mbit/s), 가장 큰 것 `/map_web` 1.57 MB · 0.7 Hz |

- 준비할 것 (실행순서 문서): PC B 웹 빌드에 Node 필요 ("Node 가 없으면 먼저 `sudo apt install -y nodejs npm`"), `pc_a.launch.py` 는 **열화상 옵션이 없음** → 열화상은 `run.py --thermal-source` 로.
- **결론: 채택 (시연 구성)**. 다만 창 3개 + 불 + 열화상으로 RTF 0.47 → 문서에 "RTF 가 낮으면 `--view split` 을 빼거나 RViz 를 닫는다".
- (기록마다 다름) 탐색 범위 설정: `int4/MULTI_PC.md` (v3) "연결이 안 될 때 2." 는 `ROS_LOCALHOST_ONLY` · `ROS_AUTOMATIC_DISCOVERY_RANGE` 가 **비어 있어야** 한다고 씀 — 12/16 실행순서 문서는 `ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET` + Fast DDS 허용 목록을 **넣음**. 또 main 의 `docs/열화상_통합실행.md` 는 한 PC 실행 기본 ROS 도메인 **105**, 로컬 검색만 (`THERMAL_DOMAIN`) — 다른 문서는 102.
- 그림·영상: PC A 쪽 영상 없음 (없음). PC B 쪽 로그는 이 PC 에 없음 (없음).
- 커밋: `b6292945` [multi-pc] 노트북 2대 실행, `14ad6a99` · `8a611351` PR #12 · #13 병합, `d294b000` / `c6e5453c` / `d879522f` --view split, `4af241fc` / `4d31c7d5` GPU PC 열화상 동기화 (main, `launch_thermal_mission.sh` · `열화상_통합실행.md`, 12/17 `8c946b2b` 에서 `int4/launch_thermal_mission.sh` · `docs/열화상_통합실행.md` 로 옮김).

## 9. RTF

> 🎬 영상: [`docs-videos-path`](https://github.com/qownsdud/ares/releases/tag/docs-videos-path) (42개) (E42 영상은 이 Release 에) · 대표 영상: [`docs-videos-highlights`](https://github.com/qownsdud/ares/releases/tag/docs-videos-highlights)

**왜 이렇게 골랐나 (요약)**
- 느린 원인은 코드가 아니라 컴퓨터 상태 (CPU 클럭이 낮게 묶임) → 재부팅 뒤 0.70 → 0.82 (E11). 운영 규칙: RTF 재기 전에 재부팅하거나 클럭부터 본다.
- 12/17 E42 는 진행 중 (웹 없이도 0.70 근처).

### E09 · RTF 다시 재기: 오늘 느린 것은 코드 탓이 아님

- 날짜: 2026-12-13 (off2 16:00, on2 16:19, old8 16:24)
- 목적: 같은 배치 RTF 가 12/12 밤 run8 0.82 → 12/13 0.71 로 떨어진 원인.
- 바꾼 것: 녹화 모두 끄고 창 없이. 지난밤 코드 `0d3db07` 따로 꺼내 실행.
- 설정: `bin/e09.sh`. 시뮬만 제자리 회전 25초 3번, 전체 주행 3번.
- 핵심 수치:

| 짧은 시험 | RTF (끝 5초) |
|---|---|
| SLAM 끔 | 0.96 |
| SLAM 켬 | 0.90 |
| 지난밤 코드 | 0.95 |

| 전체 주행 | RTF 평균 / 최저 | 찾은 사람 | 지원 | 시간 | 끝 |
|---|---|---|---|---|---|
| 지난밤 run8 (화면 녹화 중) | 0.82 / 0.72 | 3/3 | 3/3 | 268 s | 완료 |
| off2 (SLAM 끔) | 0.70 / 0.60 | 2/3 (잘못 찾음 1) | 1/3 | 600 s | 시간 초과 |
| on2 (SLAM 켬) | 0.68 / 0.58 | 3/3 | 3/3 | 600 s | 시간 초과 |
| old8 (지난밤 코드) | **0.72 / 0.64** | 2/3 | 2/2 | 173 s | 완료 |

- 로그 확인: `e09.out` on2 "perf.csv: 1072s RTF 평균 0.68 (최저 0.58) … RAM 14 GB", old8 "259s RTF 평균 0.72 (최저 0.64)". old8 의 259 s 는 README 의 173 s 와 다르다 — perf.csv 측정 구간(벽시계 추정)과 임무 시간(시뮬)의 차이로 보임 (추정).
- run8 값은 NIGHT_LOG 표 "run8 … 268 s … 0.82 (0.72)" 와 같음.
- 결론: **원인 후보 좁힘 (코드 · 녹화 · 창 모드 아님)**. SLAM 몫 0.02~0.06. 남은 후보: 컴퓨터 상태 (Firefox 등, 메모리 12 → 14 GB / CPU 과열 커널 경고 7건) — 미확인 → E11.
- 그림·영상: 없음 (녹화 끔). 로컬: `~/ares_logs/int4slam/e09.out`, `~/ares_logs/int4slam/off2/`, `~/ares_logs/int4slam/on2/`, `~/ares_logs/int4slam/old8/`, `~/ares_logs/int4slam/gpu_on2.csv`, `~/ares_logs/int4slam/gpu_off2.csv`, `~/ares_logs/int4slam/gpu_old8.csv`
- 커밋: `0c9571e0`
- 출처: E09_rtf_again/README.md, NIGHT_LOG.md 7) 표, `~/ares_logs/int4slam/e09.out`

---

### E11 · 재부팅 뒤 RTF: 0.70 → 0.82

- 날짜: 2026-12-13 (S1_off 17:40, S1_on 17:46, S1_old 17:54)
- 목적: E09 의 RTF 하락이 컴퓨터 상태 탓인지 확인.
- 바꾼 것: 재부팅 (11분 뒤 시작). 창 없음, 녹화 · 웹 화면 저장 끔.
- 설정: `NOFILM=1 bin/one.sh`, 배치 (0,0.8)(5.5,3.2)(-4,-0.5). 시뮬만 제자리 회전 25초 + 전체 주행 각 1번.
- 핵심 수치:

| 시뮬만 RTF | 재부팅 전 (E09) | 재부팅 후 |
|---|---|---|
| SLAM 끔 | 0.96 | 0.97 |
| SLAM 켬 | 0.90 | 0.92 |
| 지난밤 코드 | 0.95 | 0.95 |

| 전체 주행 | RTF 평균/최저 (전) | RTF 평균/최저 (후) | 찾은 | 지원 | 시간 | 넘어짐 | 끼임 (metrics.json) | 끝 |
|---|---|---|---|---|---|---|---|---|
| SLAM 끔 | 0.70 / 0.60 | **0.82 / 0.73** | 3/3 | 3/3 | 225 s | 0 | 0 | 완료 |
| SLAM 켬 (그림자) | 0.68 / 0.58 | **0.80 / 0.68** | 3/3 | 3/3 | 228 s | 0 | 6 | 완료 |
| 지난밤 코드 0d3db07 | 0.72 / 0.64 | **0.84 / 0.73** | 3/3 | 3/3 | 355 s | 0 | 4 | 완료 |

| 컴퓨터 상태 (주행 중 중앙값) | 재부팅 전 (ray8) | 재부팅 후 |
|---|---|---|
| CPU 최고 코어 클럭 | 4.09 GHz (metrics: 4086 MHz) | 4.94 GHz (4944 MHz) |
| CPU 온도 최고 | 89도 | 102도 |
| 속도 제한 걸린 시간 비율 (metrics) | - | 끔 0.73 · 켬 0.88 · 지난밤 0.88 |

- SLAM 위치 오차 (S1_on): 평균 0.035 / 최대 0.094 m. SLAM 의 RTF 몫 0.02.
- 끼임 수는 README 표에 없고 metrics.json 에만 있음 (shadow 6, old 4).
- 결론: **원인 확인 (CPU 클럭이 낮게 묶임, 이유 모름)**. 세 조건 모두 0.75 넘음. 운영 규칙: RTF 재기 전 재부팅하거나 클럭부터 본다. CPU 가 100도 근처에서 속도 제한 (주행 시간 73~88%) → 길게 돌리면 다시 느려질 수 있음.
- 그림·영상: Release `int4-night2-20261213/S1_rtf.png` (로컬 없음). 영상 없음 (NOFILM). 로컬: `~/ares_logs/int4slam/S1_off/`, `~/ares_logs/int4slam/S1_on/`, `~/ares_logs/int4slam/S1_old/` (perf.csv, gpu.csv, watch.csv)
- 커밋: `ada28015` docs(int4): E11 재부팅 뒤 RTF 다시 재기 (0.82), 녹화 없이 재는 옵션
- 출처: E11_rtf_after_reboot/README.md, E11 metrics.json (feature/int4-bench)

---

### E42 · RTF 점검 (12/17, 진행 중 · README 없음)

- 날짜: 2026-12-17 (폴더 10:12~10:15)
- 목적 (추정): E40 의 RTF 0.82~0.93 에 비해 E41 0.50~0.70, E44 0.65~0.67 로 떨어진 원인 찾기 (E41 README "원인 확인 중", E44 README "원인 확인 안 함"). E44 스크립트 `run_one.py` 주석: `E42_MODE` = sim (웹 없이) / web (웹, 크롬 없음) / web_chrome (지금까지와 같음).
- 바꾼 것: 지금까지 확인된 것은 `sim_only` 1번 (웹 없이로 추정).
- 설정: `plan.json` = 창 모드, 코스 C4, `step` · `step_dwa` 켬, 녹화, DWA 반폭 0.25 · 깊이 기억 8.0.
- 핵심 수치 (로그 그대로):

| 항목 | 값 | 출처 |
|---|---|---|
| RTF 점검 | [0.7, 0.71] | rtf_check.txt, dwa_course.out ("RTF 0.75 미만: 그래도 진행") |
| 주행 중 RTF (sim.log t=5…30) | 0.70, 0.71, 0.67, 0.67, 0.68, 0.68 | sim.log |
| C4 도착 | 13.2 s | course.log |
| 광선 계산 | 1.9 ms/프레임 | sim.log |

- 결론: **미정 (진행 중, 다른 세션)**. 웹 없이도 0.70 근처 → 웹/크롬만의 문제는 아닐 수 있음 (추정, 1번).
- 그림·영상: `~/ares_logs/day_1217/E42_rtf/sim_only/W0_C4_1/isaac.mp4` (26.64 s)
- 커밋: 없음 (gitlog 에 E42 없음)
- 출처: `~/ares_logs/day_1217/E42_rtf/sim_only/` 파일들, E41_low_cost/README.md, E44_turn_stop/README.md


## 10. 트러블슈팅

문제 → 원인 (숫자 근거) → 해결 → 확인한 실험 순서입니다.

### 10.1 SLAM · 라이다 · RTF

| 문제 | 원인 (숫자 근거) | 해결 | 확인 실험 |
|---|---|---|---|
| SLAM 위치가 첫 걸음부터 뒤로 끌림 (평균 4.023 m, 최대 11.453 m) | TF · 입력은 정상 (맞추기 끄면 0.0 m, E02). 설정만으론 최선 2.488 m (E03) | 아래 세 가지 | E01, E02, E03 |
| **12.5 m 빈칸 (안 맞은 빔 = 12.5 m) → 로봇 따라다니는 가짜 벽** | 맞추기가 최대 거리 밖 점도 씀 → 12.5 m 원이 로봇과 같이 움직임. 걸음당 0.26 m 밀림 (찾는 범위 ±0.25 m 끝) | 안 맞은 빔 · 지운 빔 = NaN (inf 는 뒤 점까지 버려 못 씀) | E04 (0.26 → 0.02 m, 33/407) |
| 긴 복도에서 앞뒤 위치 모호 | 26 cm 뒤로 민 자리 점수 0.962 > 정답 0.95 | odom 더 믿기: `distance_variance_penalty` 0.1, `minimum_distance_penalty` 0.1, `angle_variance_penalty` 0.35, `minimum_angle_penalty` 0.5, smear 0.05 | E05, E04 (n_dv.1_av_s.05 0.909 m) |
| **RTX 라이다 72도 조각 통째로 빠짐** | 10 Hz 한 바퀴가 화면 갱신 50번에 5조각, 갱신 밀리면 버림. shadow1 스캔 92% 가 한 조각 이상 빔, 전체 주행 72~144도 조각 31~43% | 기다리기 = RTF 0.58 로 폐기. SLAM 엔 광선 720줄 전용 라이다 (E07), robot1 탐색 라이다도 광선 (E13) | E06, E07, E10, E13 |
| robot2 광선 360줄 한 프레임 → robot1 RTX 조각 빔 | 시뮬만 72~144도 33% | robot2 광선 5프레임 나눠 쏨 (시뮬만에선 3~5%, 전체 주행에선 효과 없음 31%) | E06 |
| 광선 라이다가 사람을 못 봄 | 광선은 충돌 모양만 봄. 사람 칸 RTX 77~135 vs 광선 0~10 | 사람 메시에 충돌 모양 (`--people-solid on` 기본) | E13 |
| RTF 0.82 → 0.70 하락 | 코드 · 녹화 · 창 아님 (지난밤 코드도 0.72). CPU 최고 클럭 4.09 → 재부팅 후 4.94 GHz | 재부팅; RTF 재기 전 클럭 확인 | E09, E11 |
| SLAM 켠 RTF 비용 | 0.02~0.06 (E09), 0.02 (E11), 0.04~0.05 (E07) | 수용 (SLAM on 기본) | E07, E09, E11, E14 |
| 범위 밖 이탈 (x -20.5 까지) · 5분 넘게 같은 자리 | `INT4_BOUNDS` 가 목표 선택에만, A* 는 남쪽 경계만. 갇혀도 끝 안 남 | 범위 + 0.4 m 밖 길 막기, 30 s 뒤 끝, 순찰 지점 재선택 금지 | E12 (x -9.6~6.8, 178 s) |
| 깊이 카메라 비스듬한 가짜 벽 | 깊이 시각의 위치가 없으면 최신 위치 사용. 정확한 시각 5,418 칸 vs 0.02 s 어긋남 6,974~8,944 칸 | 0.3 s 기다리고 안 오면 버림 (조회의 약 9%) | E12 (18,897 → 6,223 칸) |
| 라이다 바닥 점 가짜 벽 (12/12) | 걸을 때 몸이 기울어 먼 바닥을 맞힘 | 점마다 높이 계산해 바닥 점 제거, 외톨이 점 제거. SLAM 은 `base_flat` + 늘 수평 광선 | NIGHT_LOG run5b/5c, E07 |
| `--slam on` 보급로봇 기지가 '틈' 으로 나옴 | 라이다에서 robot2 를 지워 그 자리가 '모름' (추정, README "것으로 본다") | robot2 가 밟은 자리 빈칸 처리 (`6540f7d1`) | E14 → S5b_forced 1번 (E15) |
| RTX 라이다가 벽 너머까지 빈 땅으로 찍음 (병원 전체) | 되돌아오지 않은 빛을 빈칸으로 봄 (stack_cmds.py 주석, 수치 없음) | `--area full` 이면 `--lidar1 ray --lidar2 ray` 자동 | 번호 없음 (코드 주석만) |
| 창 모드 탐색 650초로 보임 | 벽시계 시간, 창 2개 RTF 0.45 (시뮬로 252초) | 시뮬 시간으로 기록 | E12 |
| Nav2 멈춤 | 이 영역 기록에는 없음 (VERSION2 4-1, issue #2 는 Nav2/DWB 영역) | - | - |

### 10.2 탐색 · YOLO · 임무 · 실행

| 문제 | 원인 (숫자 근거) | 해결 | 확인한 실험 |
|---|---|---|---|
| YOLO 가 robot2 를 사람으로 잡음 (run0 에서 3번) | YOLO 가 보급로봇을 사람으로 봄 | robot2 둘레 1 m 에서 본 것은 세지 않음 | 12/12 NIGHT_LOG (run5d ~ run8: 12명 중 12명, 잘못 찾음 1 = 휠체어) |
| 사람을 놓침 (run5c, 1명) | 외톨이 벽 점이 남쪽 통로를 막음 + 두세 번만 본 사람을 다시 안 봄 | 4칸 이하 점 제거, 두세 번만 본 사람 다시 보러 감 | 12/12 NIGHT_LOG |
| shadow3 에서 (5.5, 3.2) 사람 놓침 | 33장 중 0.35 넘은 것 7장 (3.6 ~ 4.4 m, 0.8초), 가까이선 휠체어 · 안내대가 가려 0. 노드에 2번 → 후보 조건 3번 미달. "다시 보러" 가 둘레를 안 본 곳으로 되돌리기만 함 | 4번 미만은 2.3 m 떨어진 두 방향에서 먼저 다시 보러 감 (2 ~ 3 m 에서 88 ~ 100%, 1.6 ~ 2 m 21%) | E15 (S5b_forced), E17 (저절로 15번, 새로 찾음 0) |
| 누운 사람을 기본 가중치로 거의 못 찾음 | 기본 24/214, 미세조정 193/214 (같은 프레임 1,084장) | 미세조정 → 12/14 부터 `recall` 가중치 · 640 기본 | E16, E28 (mAP50 0.22 → 0.72), 커밋 `2b15ba59` (재현율 0.17 → 0.67) |
| 누운 자세가 이상함 (몸이 0.9 m 뜸, 이름표 바뀜) | 사람 모델이 팔 벌리고 서 있어 rotY 90 이면 팔 하나로 섬. test1 의 side-lying · prone 이름이 서로 바뀜 | `--people x,y,방향,자세`, 이름 바로잡고 팔 접음 | E16 |
| 오탐: 휠체어 · 카트 · 선반 · 의자 · 유리창 반사 · 빛 | 같은 물건을 되풀이해서 잘못 봄 (E27 화면 확인). 0.35 주행 3번 관제 후보 오탐 21 (E37) | conf 기준 올리기는 폐기 (E27: 0.6 이면 맞은 것 30 → 25, E37: 0.10 · 0.20 은 오탐 47 · 100). 후보 조건 강화는 보류 (E37 후속: 최고 conf ≥ 0.6 필수 → 21 → 13) | E17, E27, E28, E37, E37 후속 |
| 진짜 사람인데 좌표가 틀려 "오탐 + 못 찾음" 으로 셈 | 휠체어 · 의자 너머 사람의 깊이를 앞 가구에서 읽음 (박스 안 깊이 25% 값). 0.5 m 넘은 9번 중 7번이 앞 물체, 최대 1.39 m (씨앗 8) | 25% 유지 (중앙값은 확인 자료에서 0.30 → 0.47 로 나빠짐). 다음: 여러 방향 좌표 합치기, yolo11n-seg | E17, E27 (씨앗 8 2/3), E29 |
| **YOLO 발 위치 기준 (정답 자리)** | 누운 사람의 정답을 `--people` 의 발 자리로 두고 1.2 m 안을 "찾음" 으로 셈. 몸 가운데는 발에서 0.9 m (recount.py). E37 의 "14/15" 중 놓친 1명은 모두 누운 사람 (side 2번, prone 1번) | 몸 가운데 기준으로 다시 세니 9번 모두 5/5 → 15/15. E29 는 "몸까지 (가장 가까운 곳)" 를 따로 재서 누운 사람 최대 0.30 m (몸 중심까지는 0.72 m) | E29, E37 후속 (`recount.json`), `VERSION3.md` 6장 (아직 README 미수정) |
| (참고) 몸 가운데 거리 값이 기록마다 다름 | `int4/tools/metrics.py` 는 몸 길이 1.6 m · 가운데 0.8 m, `recount.py` · `fp_table.py` 는 0.9 m (**기록마다 다름**) | 정리 필요 | - |
| 옆의 사람을 0.8 m 에서 지나침 | 카메라가 앞 87도만 봄. 옛 주행 옆 지나침 5 / 16, 그중 4번은 사람 방향 46 ~ 51도 (화면 끝 43도 바로 밖) | `--side fov120` 추천 (지나침 39% → 24%, 마지막 확정 119 → 68 s), 기본값은 안 바꿈. 2대 120도 (B1) 는 RTF · 로봇 간 거리 문제로 보류 | E25, E35 |
| 머리 카메라가 RTF 를 깎음 | 켜면 1.00 → 0.84 (기준 0.05), 줄인 판도 임무 0.74 (기준 0.75) | 폐기 | E22, E25 |
| 보급로봇이 누운 사람 앞에서 못 멈춤 (기본 B 지원 1/3, 끼임 19) | 정차 자리 (사람에서 0.8 m) 가 팔 · 몸에 막힘, 1.0 ~ 1.5 m 앞에서 앞뒤로 움직임 | 사람 1.5 m 안 8초 못 나아가면 거기서 전달 (그 뒤 10번 동안 일어난 적 없음, version3 에 없음) | E16 |
| 보급로봇이 갇힘 (씨앗 3 시간 초과) | 정찰로봇과 마주치며 벽 모서리 0.29 m 까지 붙음, Nav2 가 앞 · 뒤 모두 "충돌 예상" 으로 거부 | `INT4_SUPPLY_ESCAPE=1`: 같은 자리 200초 시험 지원 0번 → 3번 (version3 에 없음) | E27 |
| 보급로봇이 제자리 (씨앗 15, 16) | 약 60초 · 40초, 0.35 ~ 0.6 m/s 명령에도 몸이 안 움직임, 자리가 0.3 m 넘게 흔들려 빼내기 조건에 안 듦. 무엇에 걸렸는지 확인 못 함 | 미해결 | E27 |
| 두 로봇이 너무 붙음 | 씨앗 1 중심 0.35 m (안내대 옆 좁은 길, 10초 넘게), E35 B1 seed 4 에서 0.33 m (닿은 것으로 보임), E25 S13_D_fov 0.47 m | 미해결 (B1 은 확인 전 기본값 보류) | E25, E27, E35 |
| Nav2 가 켜지다 멈춤 (보급로봇 600초 시간 초과) | planner_server "설정 완료" 응답이 사라지고 lifecycle_manager 가 끝없이 기다림 (40여 번 중 처음) | `INT4_NAV_GUARD=1`: 15초 뒤 대신 켬. 씨앗 11 에서 실제로 살림 (337초 완료) (version3 에 없음) | E26, E27 |
| 정찰로봇이 건물 밖으로 (y 34.9 m) | 몸 빼기 (10초 못 움직이면 뒤 · 옆 2.5초) 가 범위 · 벽을 안 봄. 막혔던 26곳 중 밖으로 18 | `int4/escape.py` (계산 밖으로 0), S24_outside 4초 만에 복귀 (version3 의 unstick 은 옛 방식) | E20, E24 |
| `--people "-42.4,..."` 로 실행이 바로 꺼짐 | 첫 숫자가 음수라 argparse 가 "expected one argument" | 밤샘 스크립트는 `--people=...` 로, version3 에서 고침 (`VERSION3.md` "`--people` 음수") | E37 (issue #3) |
| 새로 받은 폴더에서 YOLO 노드가 바로 죽음 | 새 ultralytics 가 pyyaml 을 깔지 않음 (`No module named 'yaml'`) | 설치 줄에 `pyyaml` | E18 |


### 10.3 경로 · 장애물 · 자세 · 열화상 · 두 PC

| # | 문제 | 원인 (숫자 근거) | 해결 | 확인한 실험 |
|---|---|---|---|---|
| T1 | **의자 밑으로 들어감 · 올라탐** (12/15 PC A t=213~226 s, 기울기 33°, 13 s 끼임) | 앉는 판 0.73 m 는 라이다 (0.47 m) 위, 깊이 카메라는 0.95 m 보다 멀 때만 판을 봄. DWA 는 그 순간 한 장만 써서 가까워지면 잊음 → `free 2.4 m` | DWA 깊이 기억 8 s (v3 기본) | E36 (C4 기준 4/4 → D8 0/4), 12/16 의자 영상 (가구 들어감 2 → 0, 최소 0.07 → 0.26 m) |
| T2 | **의자 받침 (다리 끝) 밟음** | 받침 다리는 바닥에서 뜬 폭 6 cm 막대 (윗면 0.14~0.17 m), 0.12 m 아래는 매퍼가 버림. Go2 는 떠 있는 막대 0.14 m 를 2~4/5, 실제 의자 3/5 · 1/5 만 통과 | 안 B (`--step-layer`, 기준 0.12) + DWA 연결 (`--step-dwa`) — lowcost 기본 켬 | E38, E39, E44 기본값 확인 (받침 올라탐 0, 발–받침 0.19 m) |
| T3 | **가짜 막힘 (보이는 모양 ≠ 충돌 모양)** | (-44.17, 32.3) 의 얇은 잔해: 깊이로 0.13~0.15 m 가 거리와 상관없이 보이고, 충돌 모양 스캔은 0.057 m. 안 B 0.10 에서 11~13칸 → 출발 직후 12 s 제자리 회전 | 기준 0.10 → 0.12 (12 → 8칸). 광선 라이다 입력은 가짜 0 이지만 받침 절반만 → 보류 | E39 (기준 0.12, 광선 점검) |
| T4 | **A* · DWA 폭 차이로 오락가락** | A* 부풀리기 0.28 m 설정이 버림으로 5칸 = 0.25 m (0.5 m 틈 통과), DWA 띠 반폭 0.33 m (0.66 m 틈 필요). C4 받침–가짜 칸 사이 약 0.6 m 틈에서 되돌기 13번 · 100 s | DWA 반폭 0.25 (v3 기본). A* 넓히기 (0.30 / 0.33) 는 사람 있는 구역 입구 (0.55~0.60 m 틈) 를 막아 73~86 m² 잃음 → 폐기 | E39 (B+D 2), E40 (V0 90 s · 되돌기 7 → V3 18.0 / 30.8 s) |
| T5 | **선반에 머리 접촉** | 머리 앞 끝 0.34 m 인데 DWA 띠는 반폭 0.25 m · 앞 0.15 m 부터. 큰 회전 중에도 전진 하한 0.28 → −0.95 rad/s · 0.26 m/s 로 돌며 머리가 선반 앞면을 1.5~8 cm 넘음. 가까운 점은 라이다 (0.32 m 안) · 깊이 (0.54 m 안) 에서 빠짐 | `--dwa-turn-stop` (60° · 0.45 m) — lowcost 기본 켬 | E43, E44 (켬 3번 머리 접촉 0, 여유 0.34~0.51 m) |
| T6 | **멈출 때 주저앉음 · 출렁임 ("팔굽혀펴기 자세" 로 추정)** | freeze: 멈추고 0.3 s 뒤 기본 자세 고정, KP 25 로는 몸 0.36 → 0.256 m, 흔들림 폭 0.13 m, pitch +10° (stand.csv, 이 정리에서 계산) | `--stand-mode policy` (정책에 속도 0) — main · lowcost 기본. 흔들림 0.018 m, 높이 0.352 m | 12/16 stand-mode (stand.csv, C4 1번, 전체 임무 1번) |
| T7 | **WispyFire 가 병원에서 안 보임 (추정)** | 기록된 원인 없음. 로그상 우리 Flow 파이프라인과 같이 쓸 때 `maxBlocks 12288` 로 지우고 다시 돌림 | main 통합본은 불꽃 점 (방출점) 으로 합성 열화상을 칠해 RGB 에 안 보여도 열화상엔 표시 | 12/16 WispyFire 병원 렌더 확인 (판정 글 없음) |
| T8 | **열화상 켜면 RTF 떨어짐** | `--thermal` 만 0.61, + WispyFire (원래 불꽃 점) 0.44. 불꽃 점 메시지 약 2 MB (커밋 메시지) | 불꽃 점 고정 300점 (15 kB) → 0.53. 장당 3 ms | 12/16 열화상 비교 (check5 / check5_fire / cmp/a) |
| T9 | **Nav2 복귀 멈춤 · 좁은 틈** | 좁은 잔해 틈 0.55~0.60 m (E40). 12/16 전체 임무 두 곳에서 `robot1 복귀 멈춤: Nav2 액션 상태를 모름 (mission action did not cancel; ownership unknown)` (`stand/cand_policy/bridge.log`, `follow_view2/bridge.log`). 이 두 번은 끌 때 나온 것으로 추정 (follow_view2 는 바로 뒤 `publisher's context is invalid`) | A* 부풀리기는 0.25 유지 (틈을 안 막음). 복귀 단계적 탈출은 VERSION2 에서 (이 카드 범위 밖) | E40, (VERSION2 기록) |
| T10 | **두 PC 가 서로 안 보임 · 준비** | 문서끼리 설정이 다름 (MULTI_PC.md: 탐색 범위 비워 둠 / 12/16 실행순서: SUBNET + 허용 목록). PC B 는 USB 랜 IP 가 재부팅 뒤 사라질 수 있음, 웹 빌드에 Node 필요 | 유선 10.10.0.x, `ROS_DOMAIN_ID=102`, Fast DDS 허용 목록, `ros2 topic echo /ares/heartbeat/pc_b --once` 로 확인 | 12/16 두 PC (heartbeat `상대 pc_b 연결됨`) |
| T11 | **컨트롤러가 죽음 (안 B + DWA 켰을 때)** | 안 B 칸 목록을 두 번 읽는 사이 받는 스레드가 바꿈 (V0_C4_2 첫 번째) | 한 번만 읽기 (`03de31f8`) | E40 |
| T12 | **C4 주행 RTF 가 낮아짐** | E40 0.82~0.93 → E41 0.50~0.70, E44 0.65~0.67, E45 전체 중앙 0.52 · 최소 0.46 (README; 1판은 주행 중 0.51). E42 (시뮬 + 컨트롤러만, 웹 · 크롬 없음) C4 RTF 점검 0.70 / 0.71 | 원인 확인 안 함 (README 들) | E41, E44, E42 (README 없음) |


### 10.4 이 정리에서 더한 것

| 문제 | 원인 | 해결 | 확인 |
|---|---|---|---|
| 탐색 끝난 뒤 좁은 방에서 기지로 못 돌아옴 | `failed to plan` 11번 (`~/ares_logs/day_1216/follow_view2/nav.log`). 탐색은 DWA (반폭 0.25 m), 귀환은 Nav2 (몸 0.76 × 0.48 m, inflation 0.70 m) 라 같은 틈을 다르게 봄 (추정) | 안 됨 (12장) | 12/16 Nav2 귀환 |
| 두 PC 가 서로 안 보임 (12/16) | 랜선 · 설정은 정상, PC B 에서 `pc_b.launch.py` 가 안 돌고 있었음. PC B USB 랜에 IP 가 없어 10.10.0.6 고정으로 잡음 | PC B 실행, `~/.ros/fastdds_whitelist.xml` 같게 | 12/16 두 PC |
| PC B 웹이 안 뜸 | PC B 에 Node.js 없음 (exit 127) | `nodejs npm` 설치 후 `npm ci && npm run build` | 12/16 두 PC |
| PC B 웹에 열화상 영상이 없음 | `pc_a.launch.py` 에 열화상 옵션이 없어 열화상 노드가 안 뜸 | PC A 를 `run.py --pc pc_a --thermal-source isaacpjt/scripts` 로 | 12/16 두 PC |

## 11. 현재 시연 기본값과 근거

브랜치마다 기본값이 다릅니다. 시연에 쓰는 브랜치를 먼저 정해야 합니다 (12장).

### 11.1 SLAM · 라이다 (v3 기준)

| 항목 | 현재 기본값 | 근거 실험 |
|---|---|---|
| 위치 추정 | SLAM on (`--slam on`, slam_toolbox 지도 · 위치, 탐색기 등은 `/map_fused`) — stack_cmds.py `default="on"`, VERSION3 표 | E14 (3/3 완료, RTF 그림자와 같음), 기본 on 은 version2 `78b5ce79` |
| SLAM 엔진 | slam_toolbox (online async, CeresSolver) | E08 (CPU 1.9 vs 7.2%, 360도 벽) |
| SLAM 입력 스캔 | `/robot1/scan_slam`: 광선 720줄, 몸 위 0.47 m 수평, 10 Hz, robot2 제거, 안 맞은 빔 NaN, sim `--slam-scan` (slam ≠ off 일 때 자동) | E04, E06, E07 |
| SLAM base 프레임 | `robot1/base_flat` (기울기 0; 기울면 map→odom 에 2.4도 · −12 cm 섞임 — yaml 주석) | E07 (SLAM_LOG "지시와 다르게 한 것") |
| odom 신뢰 설정 | distance_variance_penalty 0.1, minimum_distance_penalty 0.1, angle_variance_penalty 0.35, minimum_angle_penalty 0.5, correlation_search_space_smear_deviation 0.05 | E03, E04, E05 |
| 그 밖 SLAM 값 | resolution 0.05, min/max_laser_range 0.32 / 12.0, map_update_interval 2.0 (on 모드 1.0), minimum_travel_distance 0.3, minimum_travel_heading 0.3, loop_search_maximum_distance 3.0, do_loop_closing true | yaml 주석 (실험 번호 없음) |
| robot1 라이다 | ray (광선 720줄). sim_2robots 자체 기본은 rtx 이지만 run.py 가 ray 를 넘김; `--area full` (기본) 이면 자동 ray | E13 (RTF 0.87 vs 0.80), E10 |
| robot2 라이다 | ray (`--lidar2 ray`) | NIGHT_LOG (RTF 0.76 → 0.82), E06 (5프레임 나눔) |
| 사람 충돌 모양 | `--people-solid on` | E13 |
| 매퍼 깊이 시각 맞춤 | 0.3 s 기다리고 버림 | E12 |
| RTF 측정 규칙 | 재부팅 · 클럭 확인 후, 녹화 끄고 (`NOFILM=1`) | E09, E11 |
| RTF 기준 | 0.75 (SLAM 기록) / 0.8 (NIGHT_LOG) — 통일 안 됨 | E01, E07, E11 / NIGHT_LOG |
| 아래로 기울인 광선 (`--step-rays`) | 기본 꺼짐 (VERSION3; 단 12/17 workspace `25232ac9` 에서 `--step-layer` · `--step-dwa` 기본 켬, `--step-src` 기본 depth) | E39 (RTF −0.1) |

### 11.2 탐색 · YOLO · 임무 (v3 기준, 코드로 확인)

| 항목 | 현재 값 | 어디 | 근거 실험 |
|---|---|---|---|
| YOLO 가중치 | `recall` (`go2_person_yolo11n_recall.pt`, 팀원 12/14 학습) | `int4/stack_cmds.py --yolo` | E16 (누운 사람), E28 (mAP50 0.22 → 0.72, 1213 가중치), 커밋 `2b15ba59` (재현율 0.17 → 0.67, 정밀도 0.67 → 0.84), E37 |
| imgsz | 640 | `--imgsz` | E16 (미세조정 엎드림 416: 93/105, 640: 97/105), E28 (미세조정 mAP50 416 0.68, 640 0.72). `stack_cmds.py` 도움말 "recall 은 640 으로 학습" |
| YOLO conf | 0.35 | `--yolo-conf` | E37 (주행 9번 14/15 같음, 오탐 · 정지 가장 적음), E27 (0.6 폐기) |
| YOLO 확정 | 1.6 m 안에서 2번 | `go2_hospital_person_mapper.py` `min_confirm_hits=2`, `merge_radius_m=1.6` | test1 원본 값. 이 값을 정한 실험 기록 없음 (E37 은 "그대로 둠") |
| 관제 후보 | 떨어져 본 횟수 ≥ 3, 그리고 (`--min-hits` 4, 또는 최고 conf ≥ `--min-conf` 0.6 이고 2.5 s), 보낸 후보와 `--merge` 2.0 m 넘게 | `int4/mission_bridge.py` | 정한 실험 기록 없음 (12/12 `d71a0349` "멈춰서 3초 확인한 뒤 후보" 부터). E37 · E37 후속에서 그대로 둠, 강화안 보류 |
| 사람 깊이 | 박스 가운데 깊이에서 가까운 쪽 25% | `go2_hospital_person_mapper.py` `np.percentile(valid, 25)` | E29 (평균 0.18 m, 다른 방법 채택 안 함) |
| 사람 판단 대기 | 15 s 뒤 자동 지원 (`confirm_timeout_s: 15.0`, `confirm_timeout_action: SUPPORT`) | `src/ares_mission/config/mission.yaml` | 실험으로 정한 기록 없음. E37 · E27 은 이 15 s 자동 지원 상태로 측정 |
| 후보 때 정찰로봇 멈춤 | 최대 15 s (`yield_timeout_s`) | `mission_fsm_node.py`, `traffic.py` | 같음. E37: 오탐 하나마다 15 s 정지 → 0.35 에서 정지 18.3 % |
| 카메라 | 앞 1대, 87도 (**추정** 계산), 320x240, 15 Hz | `int4/sim_2robots.py` | E25 는 fov120 추천했지만 반영 안 됨. E35 는 B1 보류 |
| 다시 보러 가기 | SCOPE 탐색기에는 없음 (`--explorer legacy` 에만) | `int4/t1_nodes.py` | E15, E17 |
| 몸 빼기 (정찰로봇) | 옛 방식 (범위 · 벽 안 봄) | `mission_bridge.py unstick()` | E24 수정은 미반영 |
| 보급로봇 빼내기 · nav_guard | 없음 | - | E27 은 둘 다 켜기를 권함 (미반영) |
| 실행 | `ros2 launch ares_bringup pc_a/pc_b`, `run.py --pc/--only` | `src/ares_bringup`, `int4/stack_cmds.py` | E19, E23, MULTI_PC.md (PC 사이 약 1.8 MB/s, 유선 권장) |
| ROS_DOMAIN_ID | 102 | 환경변수 | 조 범위 101 ~ 107 (E35 README) |


### 11.3 경로 · 장애물 · 자세 · 열화상 (v3 · main · lowcost 비교)

| 항목 | v3 (`54c45717`) | main (`8c946b2b`) | lowcost (`25232ac9`, 12/17 푸시) | 근거 실험 |
|---|---|---|---|---|
| 정찰로봇 탐색 이동 | DWA (`--drive dwa`) | DWA | DWA | VERSION2 (`4dfd8850`) |
| 기지 복귀 · 비켜서기 / 보급로봇 | Nav2 DWB / RPP | 같음 | 같음 | VERSION2 |
| DWA 반폭 `--dwa-half-width` | **0.25** | 0.25 | 0.25 | E40 (컨트롤러 안 기본은 0.33, 코스 도구는 0.33 으로 돎) |
| DWA 깊이 기억 `--dwa-depth-memory` | **8 s** | 8 s | 8 s | E36 |
| DWA 큰 회전 멈춤 `--dwa-turn-stop` | 없음 | 없음 | **켬** (60°, 0.45 m) | E43, E44 |
| 안 B `--step-layer` (기준 0.12, 입력 depth) | 옵션, 끔 | 옵션, 끔 | **켬** | E38, E39 |
| 안 B → DWA `--step-dwa` | 옵션, 끔 | 옵션, 끔 | **켬** | E39, E40, E44 |
| 광선 라이다 `--step-src ray|both` | 끔 | 끔 | 끔 | E39 (RTF −0.1, 받침 절반) |
| 낮은 장애물 비용 `--dwa-low-cost` | 없음 | 없음 | 끔 (0) | E41 |
| A* 막힘 부풀리기 | 0.28 설정 (= 0.25 m 동작) | 같음 | 같음 | E40 (0.30 이상 폐기) |
| 멈췄을 때 자세 `--stand-mode` | 옵션 없음 (= freeze 동작) | **policy** | **policy** | 12/16 stand-mode |
| 열화상 | 없음 | `--thermal-source` (통합본, 지정해야 켜짐, 카메라 하향 6°, 기본 도메인 105 실행기) | main 과 같음 | 12/16 두 PC, `docs/열화상_통합실행.md` |
| 열화상 (thermal 브랜치 방식) | — | — (합쳐지지 않음) | — | `--thermal`, `--thermal-gate`, `--wispy-fire` 기본 끔, 카메라 18° 그대로 (thermal 브랜치) — 12/16 열화상 비교 |
| 탐색 목표 / SLAM / 구역 / 시간 제한 | SCOPE / on / 전체 / 없음 | 같음 | 같음 | VERSION2 · VERSION3 |
| YOLO conf | 0.35 | 0.35 | 0.35 | E37 (이 카드 범위 밖) |
| version2 와 같게 돌리는 명령 | `--dwa-half-width 0.33 --dwa-depth-memory 0` | 같음 | `... --no-dwa-turn-stop --no-step-layer --no-step-dwa` | VERSION3.md (v3 / lowcost) |

- lowcost 의 기본값 확인은 E44 `C4_default_1` 1번 + E45 전체 주행 1번 (사람 4/5, 거짓 후보 5/9, 넘어짐 0, RTF 중앙 0.52) 뿐.


## 12. 남은 문제와 시연 뒤 할 일

**먼저 할 것 (12/17 추가)**
- **E30 SCOPE vs 예전 탐색기, 같은 조건 비교**: SCOPE 를 기본으로 정한 근거 실험이 없음 (E30 은 스크립트만, 결과 없음). 같은 배치 · 같은 시간 제한 · 같은 RTF 조건에서 본 면적 · 사람 찾기 · 시간을 비교해 채택 근거를 남긴다.
- **E24 몸 빼기 수정 반영 검토**: v3 의 `unstick()` 은 범위 · 벽을 보지 않는 예전 판 (E24 는 `feature/int4-bench` 에만).
- **E27 보급로봇 빼내기 (`INT4_SUPPLY_ESCAPE`) · `nav_guard.py` 반영 검토**: E27 이 켜기를 권했지만 v3 에 없음.
- **E25 카메라 120° (`--side fov120`) 검토**: 옆 사람 지나침 대책으로 추천만 했고 기본값은 안 바꿈. v3 카메라는 약 87° (추정, focal 11.0 · aperture 20.955 로 계산).

1. **lowcost 브랜치 합치기**: turn-stop · step-layer · step-dwa 기본 켬은 lowcost 에만 (12/17 푸시, v3 · main 에 병합 전). 근거는 C4 3번 + 기본값 1번 + E45 전체 1번.
2. **회전 때 머리 옆쪽 쓸림**: turn-stop 은 앞만 막음 (E44 한계). 후보 B (반경 0.40 m 회전 범위 검사) · C (직사각 몸 + 짧은 궤적) · D (라이다 최소 0.32 → 0.20) 남음 (E43).
3. **의자 앉는 판 아래 받침**: 광선 라이다는 판에 가려 받침을 못 봄 (추정, E39). GPU 한 번에 쏘기 (Warp) 로 RTF 회복 (VERSION3 다음 할 일).
4. **좁은 틈**: C4 받침–가짜 칸 0.6 m, 문틀 접촉 0 m 기록 (E39 · E40 V0). V3 C2 몸–장애물 0.05 m. A* · DWA 여백 맞추기 후보 5개 (E39 README) 중 1 (반폭 맞추기) 만 함.
5. **RTF 하락**: C4 0.82~0.93 (E40) → 0.50~0.70 (E41~E44), 전체 중앙 0.52 (E45), 두 PC + 열화상 + 창 3개 0.47. 원인 미확인 (E42 README 없음).
6. **DWA 틱 250~700 ms 튐** (E36, 원인 모름).
7. **열화상은 정답 위치 기반 합성** → `--thermal-gate` 는 상한값. 의미 분할 기반으로 바꾸는 안 (THERMAL.md). 두 열화상 구현 (thermal 브랜치 `--thermal` vs main `--thermal-source`) 이 나란히 있음 → 하나로 정리 필요 (추정).
8. **E41 · E44 횟수 적음** (무게 3 · 6 각 1번, turn-stop 3번 + 1번).
9. **두 PC 문서 정리**: MULTI_PC.md 와 12/16 실행순서 문서의 탐색 범위 설정이 다름, 도메인 102 / 105 혼재.


**이 정리에서 더한 것**
- 좁은 방에서 Nav2 귀환 실패 (12/16): 제안 A 귀환 경로를 못 만들면 DWA 로 들어간 길 되짚기 / B Nav2 여유 줄이기 / C Nav2 로 나올 수 없는 곳은 탐색하지 않기. 정하지 않음.
- 브랜치 정리: 실험 README (E15~E29, E34, E35, E41, E43, E44) 가 v3 · main 에 없음. lowcost 의 새 기본값 (turn-stop, step-layer) 은 푸시됐지만 병합 전, thermal 브랜치는 푸시 · 병합 전.
- `pc_a.launch.py` 에 열화상 인자 추가 (지금은 `run.py --pc pc_a --thermal-source ...` 로만 켬).
- WispyFire 불꽃이 병원 안 우리 시뮬에서는 안 그려짐 (main 의 팀원 방식은 그려짐). 원인 확인 전.
- E37 후속: 누운 사람 집계를 발 대신 몸 중심으로 (VERSION3.md 6장에 할 일로 적힘).

## 13. 빠진 기록

번호나 계획은 있는데 README · 결과가 없는 것입니다.

### 13.1 SLAM · 라이다 · RTF

- **E42**: README 없음, 커밋 없음. `~/ares_logs/day_1217/E42_rtf/sim_only/` 1번만 있음 (진행 중, 다른 세션). web / web_chrome 모드 결과 없음.
- **E09/E10/E11 영상**: 녹화를 끈 실험이라 영상 없음 (정상).
- **Release 그림 · 영상 로컬 사본**: E00~E08 (`int4-slam-20261213`), E11~E14 (`int4-night2-20261213`) 의 png · mp4 는 로컬에 같은 이름 파일 없음. Release 에서 받아야 함 (gh 로 다운로드 필요, 미시도).
- **E10 전체 주행 2번**: README 가 "다시 해야 판단" — E13 이 대신 채움 (배치 A/B 각 1번).
- **SLAM_LOG "다음 단계"**: odom 에 오차를 섞은 비교, 루프 닫기 검증 — 번호 · 기록 없음 (안 한 것으로 보임, 추정).
- **E14 사람 0.7 m 빗나감**: 원인 미조사 기록만.
- **12/11 `~/ares_logs/bench`, `~/ares_logs/lidar`**: 번호 · README 없는 RTF · 라이다 벤치.
- E12 의 "12/13 낮 주행 9번" 중 개별 목록 없음 (off1, off2, on2, shadow1~3, on1, ray8, old8 로 추정).

### 13.2 탐색 · YOLO · 임무 (E20 · E30~E35 찾은 결과 포함)

| 번호 | 찾은 흔적 | 상태 |
|---|---|---|
| **E20** | README 가 있다: `int4/slam_records/E20_nav2_explore/README.md`, `S9_compare.png`, `S9_paths.png`, `metrics.json` — 태그 `int4-nav2explore-1213` / `personal/backup/20261215/feature/int4-nav2explore` 에만. 커밋 `4b7dfefd` docs(int4): E20 Nav2 탐색과 DWA 비교 기록, `c0557471` docs(int4): E20 첫 Nav2 주행이 건물 밖으로 나간 것을 바로잡아 적음, `cfea49f0` docs(int4): E20 에 탐색 비율 지표 소급. 영상 `~/ares_media/int4night2/S9_explore_dwa_run2.mp4` (70.87 s), `S9_explore_nav2_run5.mp4` (88.73 s), 기록 `~/ares_logs/int4slam/S9_dwa_1/` · `S9_dwa_2/` · `S9_nav2_1/` ~ `S9_nav2_5/`. 내용: 탐색 이동을 Nav2 로 (`--explore nav2`), 평균 탐색 시간 DWA 184초 vs Nav2 324초 → DWA 유지. 첫 Nav2 주행이 y 34.9 m 까지 나감 (E24 의 원인) | 자료 있음, 작업 브랜치 (`feature/int4-bench`) · version3 에는 없음. **경로 · Nav2 묶음에서 카드로 다룰 것** |
| **E30** | README 없음. 스크립트만 `int4/slam_records/E30_scope/scripts/` (`e30.sh`, `e30_log.py`, `e30_table.py`, `one.sh`) 가 origin/version3 등 여러 브랜치에 있음. 커밋 `6b49bb26` feat(E30): --people 에 누운 자세, 지금 탐색기의 틱당 시간 기록, `2086d7ab` feat(E30): 실행 · 기록 · 표 스크립트 (12-14). `e30.sh` 는 배치 A · B · C × (legacy 2, scope 2) 를 `~/ares_logs/scope/E30_*` 에 남기게 되어 있으나 **그 폴더는 없음 (없음).** 대신 `~/ares_logs/scope/full_scope_1/`, `full_scope_2/`, `full_yolo_1/`, `full_slam_1/`, `web_full1/`, `show_yolo14/` 와 `~/ares_logs/percep/*/` 안에 `e30_log.txt` · `e30.txt` (틱당 시간 기록) 가 있음 | 비교 주행 결과 · README 없음 (**추정**: 계획한 legacy vs scope 비교는 돌리지 않았거나 다른 이름으로 돌림) |
| **E31** | git 커밋 메시지 (모든 브랜치), issue #2 · #3, NIGHT_LOG, VERSION2/3, MULTI_PC, `~/ares_logs` (md · txt · json · py · sh · out 파일 이름과 내용), `~/ares-*/int4/slam_records/` 어디에도 없음 | 흔적 없음 (번호를 건너뛴 것으로 보임, **추정**) |
| **E32** | 위와 같음 | 흔적 없음 |
| **E33** | 위와 같음 | 흔적 없음 |
| **E34** | README 가 있다: `int4/slam_records/E34_policy/README.md` + `data/*.json` + `scripts/` — `personal/backup/20261215/feature/policy-compare` 에만. 커밋 `bbf4aa04` docs(int4): E34 걷는 정책 비교 결과. issue #2 요청 3, `~/ares_logs/issue_night_1214/morning.md`. 내용: mixed_74k 유지 (rough_fast 는 임무 3번에서 넘어짐 합 9번). 기록 `~/ares_logs/policy/`, `~/ares_logs/int4/gait_*`, `stop_*` | 자료 있음, 백업 브랜치에만. **걷기 · 자세 묶음에서 카드로 다룰 것** |
| **E35** | README 가 있다 (위 카드). `personal/backup/20261215/feature/perception-compare` 에만 | 자료 있음, 백업 브랜치에만 |

번호 없는 관련 기록 (README 없음):
- `~/ares_logs/int4/rehearsal1/` (12/14 10:42, launch, `--cam-fov 120`, 후보 로그 · `web_cand1.png` ~ `web_cand4.png`, `web_end.png`), `~/ares_logs/int4/split1/` (두 묶음), `~/ares_logs/int4/launch_1214_092341/` ~ `launch_1214_113101/` (씨앗 배치 launch): 시연 리허설로 보임 (**추정**), 결과 정리 없음.
- `~/ares_logs/day_1216/yolo_fp/`, `~/ares_logs/day_1216/missed/`: 위 "E37 후속" 카드.
- `~/ares_logs/multipc_20261215_180407_bw/` (`bw_all.json`): MULTI_PC.md 의 1.8 MB/s 근거.


### 13.3 경로 · 장애물 · 자세 · 열화상 · 두 PC

| 번호 / 이름 | 있는 것 | 없는 것 |
|---|---|---|
| E42 (RTF) | `~/ares_logs/day_1217/E42_rtf/sim_only/` (plan.json, rtf_check `[0.7, 0.71]`, gpu.csv, `W0_C4_1/isaac.mp4` 26.6 s, 도착 13.2 s) | README · 결론 · 커밋 |
| E43 · E44 그림 | README | 그림 파일 (저장소 · 로그 모두 없음) |
| E41 · E43 · E44 · E45 README | lowcost 브랜치 (12/17 푸시) · 로그 | **v3 · main 에 없음** (lowcost 병합 전) |
| 12/16 stand-mode | csv · 영상 · 그림 | README / 저장소 기록 (E 번호 없음) |
| 12/16 의자 영상 | m.csv · 영상 | README |
| 12/16 열화상 비교 | 로그 · `cmp_table.py` | README. "45,180 점" 출처. `compare.sh` 의 b · c · d (`--wispy-every 4`, `--thermal-every 2`, `--thermal-pose-min-px 40`) 실행 기록 — `cmp/` 에는 a 만 있음 |
| 12/16 WispyFire 병원 | 영상 · sim.log | 렌더 되었는지 판정 |
| 12/16 두 PC | PC A 로그 · 실행순서 문서 | PC B 로그, 임무 결과 요약, 영상 |
| E36 Release 파일 | 로컬 `batchV/*.mp4` | Release `night-20261215` 에 실제로 있는지 (확인 안 함) |
| E36 `chair_cause.png` | 저장소 (v3) | 로그 쪽 원본 (`night_1215/dwa/s11/chair_01a7.png` 가 같은 것인지 확인 안 함) |
| "팔굽혀펴기 자세" | — | 이 말이 나오는 기록 없음 (stand-mode freeze 로 추정) |

## 14. 전체 영상 목록

지금까지 실험 영상 **248개** 를 기능별 Release 9개에, 대표 영상 27개를 [`docs-videos-highlights`](https://github.com/qownsdud/ares/releases/tag/docs-videos-highlights) 에 올렸습니다 (팀 저장소, 태그는 `docs/experiments-summary` 커밋 `4896f01c`).
- 사본: H.264 (veryfast, CRF 28, 720p 이하, 소리 없음). 원본 길이 10분 넘는 영상 11개는 4배속 (`_x4`). 원본은 PC A 에 그대로 있습니다.
- 이름: `E<번호>_<주행>_<종류>.mp4`, 번호 없는 기록은 `E-<날짜·주제>_...`. 종류 sim = 시뮬 화면, web = 관제 웹, compare = 비교 영상, edit = 편집본 (Isaac + 웹 4배속 등).
- ⚠ 는 비교 표에서 뺀 주행 (이유는 비고). 빠진 영상은 14.11.

| Release | 기능 | 개수 |
|---|---|---|
| [`docs-videos-slam`](https://github.com/qownsdud/ares/releases/tag/docs-videos-slam) | SLAM · 라이다 | 9 |
| [`docs-videos-explore`](https://github.com/qownsdud/ares/releases/tag/docs-videos-explore) | 탐색 (SCOPE) · 사람 놓침 | 43 |
| [`docs-videos-path`](https://github.com/qownsdud/ares/releases/tag/docs-videos-path) | 경로 · DWA · Nav2 | 42 |
| [`docs-videos-obstacle`](https://github.com/qownsdud/ares/releases/tag/docs-videos-obstacle) | 장애물 · 딛기 판단 (의자 · 선반 · 문틀) | 55 |
| [`docs-videos-walk`](https://github.com/qownsdud/ares/releases/tag/docs-videos-walk) | 걷기 · 자세 | 30 |
| [`docs-videos-yolo`](https://github.com/qownsdud/ares/releases/tag/docs-videos-yolo) | YOLO · 사람 위치 | 3 |
| [`docs-videos-thermal`](https://github.com/qownsdud/ares/releases/tag/docs-videos-thermal) | 열화상 | 9 |
| [`docs-videos-run`](https://github.com/qownsdud/ares/releases/tag/docs-videos-run) | 두 PC · 실행 · 전체 주행 | 6 |
| [`docs-videos-early`](https://github.com/qownsdud/ares/releases/tag/docs-videos-early) | 번호 전 (12/11 ~ 12/12 첫 통합) | 51 |
| [`docs-videos-highlights`](https://github.com/qownsdud/ares/releases/tag/docs-videos-highlights) | 대표 영상 (실험마다 1개) | 27 |

### 14.1 대표 영상 (실험마다 1개)

| 실험 | 원본 | 길이 [s] | 보여 주는 것 | 공유 사본 (Release 다운로드) |
|---|---|---|---|---|
| E07 | `~/ares_logs/int4slam/shadow3/isaac.mp4` | 539.1 | 그림자 모드 전체 주행 (SLAM 전용 광선 라이다, 2/3 찾음, 카메라 · 화면 녹화) | [E07_shadow3_isaac.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-highlights/E07_shadow3_isaac.mp4) |
| E12 | `~/ares_logs/int4slam/S2_run1/isaac.mp4` | 249.0 | 범위 · 깊이 가짜 벽 고친 뒤 전체 주행 (178 s 완료) | [E12_S2_run1_isaac.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-highlights/E12_S2_run1_isaac.mp4) |
| E13 | `~/ares_logs/int4slam/S3_rayA_film/isaac.mp4` | 288.8 | robot1 광선 라이다 전체 주행, 배치 A, 3/3, 231 s | [E13_S3_rayA_film_isaac.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-highlights/E13_S3_rayA_film_isaac.mp4) |
| E14 | `~/ares_logs/int4slam/S4_onA_film/isaac.mp4` | 270.6 | --slam on 전체 주행, 배치 A, 3/3, 215 s | [E14_S4_onA_film_isaac.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-highlights/E14_S4_onA_film_isaac.mp4) |
| E15 | `~/ares_media/int4night2/S5_forced_recheck_full_run1.mp4` | 93.1 | 일부러 일으킨 다시 보러 가기 (Isaac + 웹, 4배속) | [E15_S5_forced_recheck_full_run1.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-highlights/E15_S5_forced_recheck_full_run1.mp4) |
| E16 | `~/ares_media/int4night2/S6_finetuned_lying_full_run1.mp4` | 99.8 | 미세조정 YOLO, 배치 A (서기 · 옆 · 엎드림, 3/3) | [E16_S6_finetuned_lying_full_run1.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-highlights/E16_S6_finetuned_lying_full_run1.mp4) |
| E17 | `~/ares_media/int4night2/R_random_seed5_full.mp4` | 78.9 | 무작위 씨앗 5 전체 주행 (4배속) | [E17_R_random_seed5_full.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-highlights/E17_R_random_seed5_full.mp4) |
| E19 | `~/ares_media/int4night2/S8_two_sessions_full_run1.mp4` | 88.0 | 두 묶음으로 나눠 실행한 전체 주행 (4배속) | [E19_S8_two_sessions_full_run1.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-highlights/E19_S8_two_sessions_full_run1.mp4) |
| E20 | `~/ares_media/int4night2/S9_explore_nav2_run5.mp4` | 88.7 | Nav2 탐색 이동 (비교 짝: S9_explore_dwa_run2.mp4, 4배속) | [E20_S9_explore_nav2_run5.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-highlights/E20_S9_explore_nav2_run5.mp4) |
| E23 | `~/ares_media/int4night2/S12_launch_two_sessions.mp4` | 73.6 | launch 두 묶음 전체 주행 (4배속) | [E23_S12_launch_two_sessions.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-highlights/E23_S12_launch_two_sessions.mp4) |
| E24 | `~/ares_media/int4night2/E24_escape_fix_full_run1.mp4` | 84.1 | 몸 빼기 고친 뒤 전체 주행 (4배속) | [E24_E24_escape_fix_full_run1.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-highlights/E24_E24_escape_fix_full_run1.mp4) |
| E25 | `~/ares_media/int4night2/E25_pass_by_side_before.mp4` | 15.7 | 고정 카메라로 옆 사람을 지나치는 장면 (짝: E25_found_fov120_after.mp4) | [E25_E25_pass_by_side_before.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-highlights/E25_E25_pass_by_side_before.mp4) |
| E26 | `~/ares_media/int4night2/E26_one_side_A_full_run1.mp4` | 81.1 | 배치 A 한쪽 벽 탐색 (4배속) | [E26_E26_one_side_A_full_run1.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-highlights/E26_E26_one_side_A_full_run1.mp4) |
| E27 | `~/ares_media/int4night2/E27_seed2_full_run1.mp4` | 52.3 | 대표 씨앗 2 (4배속, 164 s 완료) | [E27_E27_seed2_full_run1.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-highlights/E27_E27_seed2_full_run1.mp4) |
| E35 | `~/ares_logs/percep/film/compare_A_B1_D_seed1_x4.mp4` | 55.0 | 지나가며 찾기 A · B1 · D 나란히, seed 1, 4배속 | [E35_compare_A_B1_D_seed1_x4.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-highlights/E35_compare_A_B1_D_seed1_x4.mp4) |
| E36 | `~/ares_logs/night_1215/dwa/batchV/chair_C4_side_by_side.mp4` | 14.1 | C4 의자: 기준 (의자 밑 끼임) vs 깊이 기억 8 s (도착) | [E36_chair_C4_side_by_side.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-highlights/E36_chair_C4_side_by_side.mp4) |
| E38 | `~/ares_logs/day_1216/step_test/vid/video/chair_tip_v0.9.mp4` | 7.2 | 실제 의자 다리 끝을 0.9 m/s 로 넘기 (3/5) | [E38_chair_tip_v0.9.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-highlights/E38_chair_tip_v0.9.mp4) |
| E39 | `~/ares_logs/day_1216/stepB012/1/B012D_C4_1/isaac.mp4` | 41.1 | 안 B 0.12 + DWA 연결, C4 받침 올라탐 0, 27.6 s 도착 | [E39_B012D_C4_1_isaac.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-highlights/E39_B012D_C4_1_isaac.mp4) |
| E40 | `~/ares_logs/day_1216/width/s1/V0_C4_1/isaac.mp4` | 111.2 | 반폭 0.33: 문틀 앞 오락가락, 되돌기 7 (짝: V3_C4_2 반폭 0.25, 18.0 s) | [E40_V0_C4_1_isaac.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-highlights/E40_V0_C4_1_isaac.mp4) |
| E41 | `~/ares_logs/day_1217/E41_low_cost/compare_C4.mp4` | 32.3 | 낮은 장애물 비용 무게 0 / 3 / 6 나란히 | [E41_compare_C4.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-highlights/E41_compare_C4.mp4) |
| E43 | `~/ares_logs/day_1217/E41_low_cost/C4_W0_1/W0_C4_1/isaac.mp4` | 44.1 | 12.8~13.2 s 큰 회전 중 머리가 선반으로 들어감 | [E43_W0_C4_1_isaac.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-highlights/E43_W0_C4_1_isaac.mp4) |
| E44 | `~/ares_logs/day_1217/E44_turn_stop/C4_T_2/W0T_C4_2/isaac.mp4` | 28.8 | turn-stop 켬: 선반 앞 제자리 회전 후 진행, 접촉 0 | [E44_W0T_C4_2_isaac.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-highlights/E44_W0T_C4_2_isaac.mp4) |
| E42 | `~/ares_logs/day_1217/E42_rtf/sim_only/W0_C4_1/isaac.mp4` | 26.6 | 웹 · 크롬 없이 C4 (RTF 비교용, 진행 중 실험) | [E42_W0_C4_1_isaac.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-highlights/E42_W0_C4_1_isaac.mp4) |
| 12/16 stand-mode | `~/ares_logs/day_1216/stand/cur.mp4` | 31.8 | freeze: 멈출 때 주저앉고 출렁임 (비교 pol.mp4) | [1216_stand_cur.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-highlights/1216_stand_cur.mp4) |
| 12/16 의자 영상 | `~/ares_logs/day_1216/chair_video2/chair_C4_before_after.mp4` | 35.2 | C4 예전 설정 (의자 상자 2번) vs 새 설정 (0번) 나란히 | [1216_chair_chair_C4_before_after.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-highlights/1216_chair_chair_C4_before_after.mp4) |
| 12/16 열화상 비교 | `~/ares_logs/day_1216/thermal/cmp/a/isaac.mp4` | 223.4 | 고정 300점 WispyFire + 열화상 주행 (Isaac 화면) | [1216_thermal_a_isaac.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-highlights/1216_thermal_a_isaac.mp4) |
| 12/16 WispyFire | `~/ares_logs/day_1216/thermal/wispy_hosp5/hosp.mp4` | 19.7 | 병원 로비 불 자리 고정 시점 (불꽃 렌더 확인용) | [1216_wispy_hosp.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-highlights/1216_wispy_hosp.mp4) |

### 14.2 SLAM · 라이다 — [`docs-videos-slam`](https://github.com/qownsdud/ares/releases/tag/docs-videos-slam)

| 파일 | 실험 | 주행 | 종류 | 원본 길이 [s] | 비고 |
|---|---|---|---|---|---|
| [E07_shadow3_isaac_slam_x4_edit.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-slam/E07_shadow3_isaac_slam_x4_edit.mp4) | E07 | shadow3_isaac_slam_x4 | 편집본 (Isaac + SLAM 지도, 4배속) | 81 |  |
| [E07_shadow3_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-slam/E07_shadow3_sim.mp4) | E07 | shadow3 | 시뮬 화면 | 539 |  |
| [E12_S2_bounds_fix_full_run1_edit.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-slam/E12_S2_bounds_fix_full_run1_edit.mp4) | E12 | S2_bounds_fix_full_run1 | 편집본 (Isaac + 웹, 4배속) | 62 | Release int4-night2-20261213 원본 |
| [E12_S2_problem_out_of_bounds_shadow3_edit.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-slam/E12_S2_problem_out_of_bounds_shadow3_edit.mp4) | E12 | S2_problem_out_of_bounds_shadow3 | 편집본 (Isaac + 웹, 4배속) | 28 | Release int4-night2-20261213 원본 |
| [E12_S2_run1_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-slam/E12_S2_run1_sim.mp4) | E12 | S2_run1 | 시뮬 화면 | 249 |  |
| [E13_S3_lidar1_ray_full_run_edit.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-slam/E13_S3_lidar1_ray_full_run_edit.mp4) | E13 | S3_lidar1_ray_full_run | 편집본 (Isaac + 웹, 4배속) | 72 | Release int4-night2-20261213 원본 |
| [E13_S3_rayA_film_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-slam/E13_S3_rayA_film_sim.mp4) | E13 | S3_rayA_film | 시뮬 화면 | 289 |  |
| [E14_S4_onA_film_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-slam/E14_S4_onA_film_sim.mp4) | E14 | S4_onA_film | 시뮬 화면 | 271 |  |
| [E14_S4_slam_on_full_run1_edit.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-slam/E14_S4_slam_on_full_run1_edit.mp4) | E14 | S4_slam_on_full_run1 | 편집본 (Isaac + 웹, 4배속) | 68 | Release int4-night2-20261213 원본 |

### 14.3 탐색 (SCOPE) · 사람 놓침 — [`docs-videos-explore`](https://github.com/qownsdud/ares/releases/tag/docs-videos-explore)

| 파일 | 실험 | 주행 | 종류 | 원본 길이 [s] | 비고 |
|---|---|---|---|---|---|
| [E-1214scope_full_scope_1_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-explore/E-1214scope_full_scope_1_sim.mp4) | 1214scope | full_scope_1 | 시뮬 화면 | 217 | SCOPE 전체 주행 (이슈 #2 분석) |
| [E-1214scope_full_scope_2_sim_x4.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-explore/E-1214scope_full_scope_2_sim_x4.mp4) | 1214scope | full_scope_2 | 시뮬 화면 | 837 | SCOPE 전체 주행 (이슈 #2 분석) · 4배속 사본 |
| [E-1214scope_full_slam_1_sim_x4.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-explore/E-1214scope_full_slam_1_sim_x4.mp4) | 1214scope | full_slam_1 | 시뮬 화면 | 1728 | SCOPE 전체 주행 (이슈 #2 분석) · 4배속 사본 |
| [E-1214scope_full_yolo_1_sim_x4.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-explore/E-1214scope_full_yolo_1_sim_x4.mp4) | 1214scope | full_yolo_1 | 시뮬 화면 | 1087 | SCOPE 전체 주행 (이슈 #2 분석) · 4배속 사본 |
| [E-1214scope_show_yolo14_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-explore/E-1214scope_show_yolo14_sim.mp4) | 1214scope | show_yolo14 | 시뮬 화면 | 220 | SCOPE 전체 주행 (이슈 #2 분석) |
| [E-1214scope_web_full1_sim_x4.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-explore/E-1214scope_web_full1_sim_x4.mp4) | 1214scope | web_full1 | 시뮬 화면 | 895 | SCOPE 전체 주행 (이슈 #2 분석) · 4배속 사본 |
| [E-1214turnarc_S18_arc_seed14_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-explore/E-1214turnarc_S18_arc_seed14_sim.mp4) | 1214turnarc | S18_arc_seed14 | 시뮬 화면 | 316 |  |
| [E-1214turnarc_S18_arc_seed16_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-explore/E-1214turnarc_S18_arc_seed16_sim.mp4) | 1214turnarc | S18_arc_seed16 | 시뮬 화면 | 330 |  |
| [E-1214turnarc_S18_arc_seed18_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-explore/E-1214turnarc_S18_arc_seed18_sim.mp4) | 1214turnarc | S18_arc_seed18 | 시뮬 화면 | 284 |  |
| [E-1214turnarc_S18_fast_seed14_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-explore/E-1214turnarc_S18_fast_seed14_sim.mp4) | 1214turnarc | S18_fast_seed14 | 시뮬 화면 | 399 |  |
| [E-1214turnarc_S18_fast_seed16_sim_x4.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-explore/E-1214turnarc_S18_fast_seed16_sim_x4.mp4) | 1214turnarc | S18_fast_seed16 | 시뮬 화면 | 626 |  · 4배속 사본 |
| [E-1214turnarc_S18_fast_seed18_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-explore/E-1214turnarc_S18_fast_seed18_sim.mp4) | 1214turnarc | S18_fast_seed18 | 시뮬 화면 | 314 |  |
| [E-1214turnarc_S18_spin_seed16_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-explore/E-1214turnarc_S18_spin_seed16_sim.mp4) | 1214turnarc | S18_spin_seed16 | 시뮬 화면 | 395 |  |
| [E-1214turnarc_S18_spin_seed18_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-explore/E-1214turnarc_S18_spin_seed18_sim.mp4) | 1214turnarc | S18_spin_seed18 | 시뮬 화면 | 266 |  |
| [E-1214turnarc_S18_spin_seed20_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-explore/E-1214turnarc_S18_spin_seed20_sim.mp4) | 1214turnarc | S18_spin_seed20 | 시뮬 화면 | 176 |  |
| [E15_S5_forced_recheck_full_run1_edit.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-explore/E15_S5_forced_recheck_full_run1_edit.mp4) | E15 | S5_forced_recheck_full_run1 | 편집본 (Isaac + 웹, 4배속) | 93 | Release int4-night2-20261213 원본 |
| [E15_S5_recheck_full_run1_edit.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-explore/E15_S5_recheck_full_run1_edit.mp4) | E15 | S5_recheck_full_run1 | 편집본 (Isaac + 웹, 4배속) | 82 | Release int4-night2-20261213 원본 |
| [E15_S5_recheck_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-explore/E15_S5_recheck_sim.mp4) | E15 | S5_recheck | 시뮬 화면 | 329 |  |
| [E15_S5b_forced_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-explore/E15_S5b_forced_sim.mp4) | E15 | S5b_forced | 시뮬 화면 | 372 |  |
| [E17_R_random_seed5_full_edit.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-explore/E17_R_random_seed5_full_edit.mp4) | E17 | R_random_seed5_full | 편집본 (Isaac + 웹, 4배속) | 79 | Release int4-night2-20261213 원본 |
| [E17_R_seed5_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-explore/E17_R_seed5_sim.mp4) | E17 | R_seed5 | 시뮬 화면 | 316 |  |
| [E25_E25_found_fov120_after_edit.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-explore/E25_E25_found_fov120_after_edit.mp4) | E25 | E25_found_fov120_after | 편집본 (Isaac + 웹, 4배속) | 14 | Release int4-night2-20261213 원본 |
| [E25_E25_fov120_full_run1_edit.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-explore/E25_E25_fov120_full_run1_edit.mp4) | E25 | E25_fov120_full_run1 | 편집본 (Isaac + 웹, 4배속) | 63 | Release int4-night2-20261213 원본 |
| [E25_E25_pass_by_side_before_edit.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-explore/E25_E25_pass_by_side_before_edit.mp4) | E25 | E25_pass_by_side_before | 편집본 (Isaac + 웹, 4배속) | 16 | Release int4-night2-20261213 원본 |
| [E25_S13_A_fov120_1_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-explore/E25_S13_A_fov120_1_sim.mp4) | E25 | S13_A_fov120_1 | 시뮬 화면 | 254 |  |
| [E25_S13_A_off_1_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-explore/E25_S13_A_off_1_sim.mp4) | E25 | S13_A_off_1 | 시뮬 화면 | 325 |  |
| [E25_S13_A_turn_1_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-explore/E25_S13_A_turn_1_sim.mp4) | E25 | S13_A_turn_1 | 시뮬 화면 | 315 |  |
| [E26_E26_one_side_A_full_run1_edit.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-explore/E26_E26_one_side_A_full_run1_edit.mp4) | E26 | E26_one_side_A_full_run1 | 편집본 (Isaac + 웹, 4배속) | 81 | Release int4-night2-20261213 원본 |
| [E26_E26_one_side_B_full_run1_edit.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-explore/E26_E26_one_side_B_full_run1_edit.mp4) | E26 | E26_one_side_B_full_run1 | 편집본 (Isaac + 웹, 4배속) | 114 | Release int4-night2-20261213 원본 |
| [E26_S14_A_one_1_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-explore/E26_S14_A_one_1_sim.mp4) | E26 | S14_A_one_1 | 시뮬 화면 | 324 |  |
| [E26_S14_B_both_1_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-explore/E26_S14_B_both_1_sim.mp4) | E26 | S14_B_both_1 | 시뮬 화면 | 395 |  |
| [E26_S14_B_one_1_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-explore/E26_S14_B_one_1_sim.mp4) | E26 | S14_B_one_1 | 시뮬 화면 | 455 |  |
| [E26_S14_void_A_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-explore/E26_S14_void_A_sim.mp4) | E26 | S14_void_A | 시뮬 화면 | 373 |  |
| [E27_E27_seed1_full_slow_run1_edit.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-explore/E27_E27_seed1_full_slow_run1_edit.mp4) | E27 | E27_seed1_full_slow_run1 | 편집본 (Isaac + 웹, 4배속) | 140 | Release int4-night2-20261213 원본 |
| [E27_E27_seed1_robots_too_close_edit.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-explore/E27_E27_seed1_robots_too_close_edit.mp4) | E27 | E27_seed1_robots_too_close | 편집본 (Isaac + 웹, 4배속) | 18 | Release int4-night2-20261213 원본 |
| [E27_E27_seed2_full_run1_edit.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-explore/E27_E27_seed2_full_run1_edit.mp4) | E27 | E27_seed2_full_run1 | 편집본 (Isaac + 웹, 4배속) | 52 | Release int4-night2-20261213 원본 |
| [E27_E27_seed3_again_with_escape_edit.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-explore/E27_E27_seed3_again_with_escape_edit.mp4) | E27 | E27_seed3_again_with_escape | 편집본 (Isaac + 웹, 4배속) | 114 | Release int4-night2-20261213 원본 |
| [E27_S15_seed1_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-explore/E27_S15_seed1_sim.mp4) | E27 | S15_seed1 | 시뮬 화면 | 561 |  |
| [E27_S15_seed2_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-explore/E27_S15_seed2_sim.mp4) | E27 | S15_seed2 | 시뮬 화면 | 209 |  |
| [E27_S15_seed3_esc_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-explore/E27_S15_seed3_esc_sim.mp4) | E27 | S15_seed3_esc | 시뮬 화면 | 455 |  |
| [E35_compare_A_B1_D_seed1_x4_compare.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-explore/E35_compare_A_B1_D_seed1_x4_compare.mp4) | E35 | compare_A_B1_D_seed1_x4 | 비교 영상 | 55 |  |
| [E35_fisheye_C2_seed1_x1_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-explore/E35_fisheye_C2_seed1_x1_sim.mp4) | E35 | fisheye_C2_seed1_x1 | 시뮬 화면 | 25 |  |
| [E35_pass_person3_seed1_x1_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-explore/E35_pass_person3_seed1_x1_sim.mp4) | E35 | pass_person3_seed1_x1 | 시뮬 화면 | 10 |  |

### 14.4 경로 · DWA · Nav2 — [`docs-videos-path`](https://github.com/qownsdud/ares/releases/tag/docs-videos-path)

| 파일 | 실험 | 주행 | 종류 | 원본 길이 [s] | 비고 |
|---|---|---|---|---|---|
| [E20_S9_dwa_2_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-path/E20_S9_dwa_2_sim.mp4) | E20 | S9_dwa_2 | 시뮬 화면 | 284 |  |
| [E20_S9_explore_dwa_run2_edit.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-path/E20_S9_explore_dwa_run2_edit.mp4) | E20 | S9_explore_dwa_run2 | 편집본 (Isaac + 웹, 4배속) | 71 | Release int4-night2-20261213 원본 |
| [E20_S9_explore_nav2_run5_edit.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-path/E20_S9_explore_nav2_run5_edit.mp4) | E20 | S9_explore_nav2_run5 | 편집본 (Isaac + 웹, 4배속) | 89 | Release int4-night2-20261213 원본 |
| [E20_S9_nav2_3_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-path/E20_S9_nav2_3_sim.mp4) | E20 | S9_nav2_3 | 시뮬 화면 | 451 |  |
| [E20_S9_nav2_5_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-path/E20_S9_nav2_5_sim.mp4) | E20 | S9_nav2_5 | 시뮬 화면 | 355 |  |
| [E24_E24_escape_fix_full_run1_edit.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-path/E24_E24_escape_fix_full_run1_edit.mp4) | E24 | E24_escape_fix_full_run1 | 편집본 (Isaac + 웹, 4배속) | 84 | Release int4-night2-20261213 원본 |
| [E24_S24_escape_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-path/E24_S24_escape_sim.mp4) | E24 | S24_escape | 시뮬 화면 | 387 |  |
| [E36_chair_C4_side_by_side_compare.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-path/E36_chair_C4_side_by_side_compare.mp4) | E36 | chair_C4_side_by_side | 비교 영상 | 14 |  |
| [E36_turn_C2_side_by_side_compare.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-path/E36_turn_C2_side_by_side_compare.mp4) | E36 | turn_C2_side_by_side | 비교 영상 | 14 |  |
| [E36_vid_D8_C2_1_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-path/E36_vid_D8_C2_1_sim.mp4) | E36 | vid_D8_C2_1 | 시뮬 화면 | 33 |  |
| [E36_vid_D8_C4_1_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-path/E36_vid_D8_C4_1_sim.mp4) | E36 | vid_D8_C4_1 | 시뮬 화면 | 40 |  |
| [E36_vid_base_C2_1_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-path/E36_vid_base_C2_1_sim.mp4) | E36 | vid_base_C2_1 | 시뮬 화면 | 30 |  |
| [E36_vid_base_C4_1_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-path/E36_vid_base_C4_1_sim.mp4) | E36 | vid_base_C4_1 | 시뮬 화면 | 175 |  |
| [E40_old_V0_C2_1_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-path/E40_old_V0_C2_1_sim.mp4) | E40 | old_V0_C2_1 | 시뮬 화면 | 38 | ⚠ 표에서 뺀 주행 (궤적이 덮어써짐, old_no_trace) |
| [E40_old_V0_C2_2_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-path/E40_old_V0_C2_2_sim.mp4) | E40 | old_V0_C2_2 | 시뮬 화면 | 42 | ⚠ 표에서 뺀 주행 (궤적이 덮어써짐, old_no_trace) |
| [E40_old_V0_C4_1_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-path/E40_old_V0_C4_1_sim.mp4) | E40 | old_V0_C4_1 | 시뮬 화면 | 42 | ⚠ 표에서 뺀 주행 (궤적이 덮어써짐, old_no_trace) |
| [E40_old_V3_C2_1_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-path/E40_old_V3_C2_1_sim.mp4) | E40 | old_V3_C2_1 | 시뮬 화면 | 43 | ⚠ 표에서 뺀 주행 (궤적이 덮어써짐, old_no_trace) |
| [E40_old_V3_C2_2_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-path/E40_old_V3_C2_2_sim.mp4) | E40 | old_V3_C2_2 | 시뮬 화면 | 41 | ⚠ 표에서 뺀 주행 (궤적이 덮어써짐, old_no_trace) |
| [E40_old_V3_C4_1_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-path/E40_old_V3_C4_1_sim.mp4) | E40 | old_V3_C4_1 | 시뮬 화면 | 27 | ⚠ 표에서 뺀 주행 (궤적이 덮어써짐, old_no_trace) |
| [E40_old_V3_C4_2_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-path/E40_old_V3_C4_2_sim.mp4) | E40 | old_V3_C4_2 | 시뮬 화면 | 27 | ⚠ 표에서 뺀 주행 (궤적이 덮어써짐, old_no_trace) |
| [E40_old_crashed_V0_C4_2_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-path/E40_old_crashed_V0_C4_2_sim.mp4) | E40 | old_crashed_V0_C4_2 | 시뮬 화면 | 93 | ⚠ 중간에 꺼진 주행 (이름 crashed, 궤적 없음) |
| [E40_s1_V0_C2_1_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-path/E40_s1_V0_C2_1_sim.mp4) | E40 | s1_V0_C2_1 | 시뮬 화면 | 30 | 반폭 0.33 |
| [E40_s1_V0_C2_2_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-path/E40_s1_V0_C2_2_sim.mp4) | E40 | s1_V0_C2_2 | 시뮬 화면 | 33 | 반폭 0.33 |
| [E40_s1_V0_C4_1_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-path/E40_s1_V0_C4_1_sim.mp4) | E40 | s1_V0_C4_1 | 시뮬 화면 | 111 | 반폭 0.33 |
| [E40_s1_V3_C2_1_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-path/E40_s1_V3_C2_1_sim.mp4) | E40 | s1_V3_C2_1 | 시뮬 화면 | 34 | 반폭 0.25 |
| [E40_s1_V3_C2_2_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-path/E40_s1_V3_C2_2_sim.mp4) | E40 | s1_V3_C2_2 | 시뮬 화면 | 33 | 반폭 0.25 |
| [E40_s1_V3_C4_1_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-path/E40_s1_V3_C4_1_sim.mp4) | E40 | s1_V3_C4_1 | 시뮬 화면 | 41 | 반폭 0.25 |
| [E40_s1_V3_C4_2_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-path/E40_s1_V3_C4_2_sim.mp4) | E40 | s1_V3_C4_2 | 시뮬 화면 | 29 | 반폭 0.25 |
| [E40_s2_V0_C4_2_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-path/E40_s2_V0_C4_2_sim.mp4) | E40 | s2_V0_C4_2 | 시뮬 화면 | 35 | 반폭 0.33 |
| [E42_sim_only_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-path/E42_sim_only_sim.mp4) | E42 | sim_only | 시뮬 화면 | 27 |  |
| [E44_C2_T_1_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-path/E44_C2_T_1_sim.mp4) | E44 | C2_T_1 | 시뮬 화면 | 39 |  |
| [E44_C2_T_1_web.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-path/E44_C2_T_1_web.mp4) | E44 | C2_T_1 | 관제 웹 | 52 |  |
| [E44_C4_T_1_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-path/E44_C4_T_1_sim.mp4) | E44 | C4_T_1 | 시뮬 화면 | 28 |  |
| [E44_C4_T_1_web.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-path/E44_C4_T_1_web.mp4) | E44 | C4_T_1 | 관제 웹 | 42 |  |
| [E44_C4_T_2_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-path/E44_C4_T_2_sim.mp4) | E44 | C4_T_2 | 시뮬 화면 | 29 |  |
| [E44_C4_T_2_web.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-path/E44_C4_T_2_web.mp4) | E44 | C4_T_2 | 관제 웹 | 42 |  |
| [E44_C4_T_3_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-path/E44_C4_T_3_sim.mp4) | E44 | C4_T_3 | 시뮬 화면 | 33 |  |
| [E44_C4_T_3_web.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-path/E44_C4_T_3_web.mp4) | E44 | C4_T_3 | 관제 웹 | 46 |  |
| [E44_C4_default_1_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-path/E44_C4_default_1_sim.mp4) | E44 | C4_default_1 | 시뮬 화면 | 29 |  |
| [E44_C4_default_1_web.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-path/E44_C4_default_1_web.mp4) | E44 | C4_default_1 | 관제 웹 | 42 |  |
| [E45_full_default_sim_x4.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-path/E45_full_default_sim_x4.mp4) | E45 | full_default | 시뮬 화면 | 1798 |  · 4배속 사본 |
| [E45_full_default_web_x4.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-path/E45_full_default_web_x4.mp4) | E45 | full_default | 관제 웹 | 1860 |  · 4배속 사본 |

### 14.5 장애물 · 딛기 판단 (의자 · 선반 · 문틀) — [`docs-videos-obstacle`](https://github.com/qownsdud/ares/releases/tag/docs-videos-obstacle)

| 파일 | 실험 | 주행 | 종류 | 원본 길이 [s] | 비고 |
|---|---|---|---|---|---|
| [E-1216chair_C4_before_after_compare.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-obstacle/E-1216chair_C4_before_after_compare.mp4) | 1216chair | C4_before_after | 비교 영상 | 35 |  |
| [E-1216chair_new_chair_C1_1_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-obstacle/E-1216chair_new_chair_C1_1_sim.mp4) | 1216chair | new_chair_C1_1 | 시뮬 화면 | 48 | 새 설정 (깊이 기억 8 s, 반폭 0.25) |
| [E-1216chair_new_chair_C4_1_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-obstacle/E-1216chair_new_chair_C4_1_sim.mp4) | 1216chair | new_chair_C4_1 | 시뮬 화면 | 29 | 새 설정 (깊이 기억 8 s, 반폭 0.25) |
| [E-1216chair_old_chair_C1_1_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-obstacle/E-1216chair_old_chair_C1_1_sim.mp4) | 1216chair | old_chair_C1_1 | 시뮬 화면 | 11 | ⚠ 녹화 도중 멈춘 주행 (C1, 이전 설정 실행 중단) |
| [E-1216chair_old_chair_C4_1_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-obstacle/E-1216chair_old_chair_C4_1_sim.mp4) | 1216chair | old_chair_C4_1 | 시뮬 화면 | 35 | 이전 설정 (깊이 기억 0, 반폭 0.33) |
| [E38_bar0.10_a0_v0.4_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-obstacle/E38_bar0.10_a0_v0.4_sim.mp4) | E38 | bar0.10_a0_v0.4 | 시뮬 화면 | 11 | 턱 · 막대 · 의자 다리 넘기 |
| [E38_bar0.10_a0_v0.9_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-obstacle/E38_bar0.10_a0_v0.9_sim.mp4) | E38 | bar0.10_a0_v0.9 | 시뮬 화면 | 6 | 턱 · 막대 · 의자 다리 넘기 |
| [E38_bar0.10_a45_v0.9_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-obstacle/E38_bar0.10_a45_v0.9_sim.mp4) | E38 | bar0.10_a45_v0.9 | 시뮬 화면 | 7 | 턱 · 막대 · 의자 다리 넘기 |
| [E38_bar0.14_a0_v0.4_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-obstacle/E38_bar0.14_a0_v0.4_sim.mp4) | E38 | bar0.14_a0_v0.4 | 시뮬 화면 | 13 | 턱 · 막대 · 의자 다리 넘기 |
| [E38_bar0.14_a0_v0.9_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-obstacle/E38_bar0.14_a0_v0.9_sim.mp4) | E38 | bar0.14_a0_v0.9 | 시뮬 화면 | 11 | 턱 · 막대 · 의자 다리 넘기 |
| [E38_bar0.14_a45_v0.9_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-obstacle/E38_bar0.14_a45_v0.9_sim.mp4) | E38 | bar0.14_a45_v0.9 | 시뮬 화면 | 12 | 턱 · 막대 · 의자 다리 넘기 |
| [E38_bar0.18_a0_v0.4_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-obstacle/E38_bar0.18_a0_v0.4_sim.mp4) | E38 | bar0.18_a0_v0.4 | 시뮬 화면 | 11 | 턱 · 막대 · 의자 다리 넘기 |
| [E38_bar0.18_a0_v0.9_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-obstacle/E38_bar0.18_a0_v0.9_sim.mp4) | E38 | bar0.18_a0_v0.9 | 시뮬 화면 | 8 | 턱 · 막대 · 의자 다리 넘기 |
| [E38_bar0.18_a45_v0.9_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-obstacle/E38_bar0.18_a45_v0.9_sim.mp4) | E38 | bar0.18_a45_v0.9 | 시뮬 화면 | 10 | 턱 · 막대 · 의자 다리 넘기 |
| [E38_box0.04_a0_v0.9_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-obstacle/E38_box0.04_a0_v0.9_sim.mp4) | E38 | box0.04_a0_v0.9 | 시뮬 화면 | 7 | 턱 · 막대 · 의자 다리 넘기 |
| [E38_box0.04_a45_v0.9_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-obstacle/E38_box0.04_a45_v0.9_sim.mp4) | E38 | box0.04_a45_v0.9 | 시뮬 화면 | 6 | 턱 · 막대 · 의자 다리 넘기 |
| [E38_box0.08_a0_v0.9_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-obstacle/E38_box0.08_a0_v0.9_sim.mp4) | E38 | box0.08_a0_v0.9 | 시뮬 화면 | 6 | 턱 · 막대 · 의자 다리 넘기 |
| [E38_box0.08_a45_v0.9_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-obstacle/E38_box0.08_a45_v0.9_sim.mp4) | E38 | box0.08_a45_v0.9 | 시뮬 화면 | 7 | 턱 · 막대 · 의자 다리 넘기 |
| [E38_box0.10_a0_v0.4_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-obstacle/E38_box0.10_a0_v0.4_sim.mp4) | E38 | box0.10_a0_v0.4 | 시뮬 화면 | 11 | 턱 · 막대 · 의자 다리 넘기 |
| [E38_box0.10_a0_v0.9_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-obstacle/E38_box0.10_a0_v0.9_sim.mp4) | E38 | box0.10_a0_v0.9 | 시뮬 화면 | 6 | 턱 · 막대 · 의자 다리 넘기 |
| [E38_box0.10_a45_v0.9_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-obstacle/E38_box0.10_a45_v0.9_sim.mp4) | E38 | box0.10_a45_v0.9 | 시뮬 화면 | 7 | 턱 · 막대 · 의자 다리 넘기 |
| [E38_box0.12_a0_v0.4_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-obstacle/E38_box0.12_a0_v0.4_sim.mp4) | E38 | box0.12_a0_v0.4 | 시뮬 화면 | 13 | 턱 · 막대 · 의자 다리 넘기 |
| [E38_box0.12_a0_v0.9_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-obstacle/E38_box0.12_a0_v0.9_sim.mp4) | E38 | box0.12_a0_v0.9 | 시뮬 화면 | 7 | 턱 · 막대 · 의자 다리 넘기 |
| [E38_box0.12_a45_v0.9_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-obstacle/E38_box0.12_a45_v0.9_sim.mp4) | E38 | box0.12_a45_v0.9 | 시뮬 화면 | 6 | 턱 · 막대 · 의자 다리 넘기 |
| [E38_box0.14_a0_v0.4_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-obstacle/E38_box0.14_a0_v0.4_sim.mp4) | E38 | box0.14_a0_v0.4 | 시뮬 화면 | 11 | 턱 · 막대 · 의자 다리 넘기 |
| [E38_box0.14_a0_v0.9_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-obstacle/E38_box0.14_a0_v0.9_sim.mp4) | E38 | box0.14_a0_v0.9 | 시뮬 화면 | 7 | 턱 · 막대 · 의자 다리 넘기 |
| [E38_box0.14_a45_v0.9_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-obstacle/E38_box0.14_a45_v0.9_sim.mp4) | E38 | box0.14_a45_v0.9 | 시뮬 화면 | 6 | 턱 · 막대 · 의자 다리 넘기 |
| [E38_box0.16_a0_v0.4_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-obstacle/E38_box0.16_a0_v0.4_sim.mp4) | E38 | box0.16_a0_v0.4 | 시뮬 화면 | 13 | 턱 · 막대 · 의자 다리 넘기 |
| [E38_box0.16_a0_v0.9_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-obstacle/E38_box0.16_a0_v0.9_sim.mp4) | E38 | box0.16_a0_v0.9 | 시뮬 화면 | 6 | 턱 · 막대 · 의자 다리 넘기 |
| [E38_box0.16_a45_v0.9_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-obstacle/E38_box0.16_a45_v0.9_sim.mp4) | E38 | box0.16_a45_v0.9 | 시뮬 화면 | 7 | 턱 · 막대 · 의자 다리 넘기 |
| [E38_box0.20_a0_v0.9_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-obstacle/E38_box0.20_a0_v0.9_sim.mp4) | E38 | box0.20_a0_v0.9 | 시뮬 화면 | 7 | 턱 · 막대 · 의자 다리 넘기 |
| [E38_box0.20_a45_v0.9_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-obstacle/E38_box0.20_a45_v0.9_sim.mp4) | E38 | box0.20_a45_v0.9 | 시뮬 화면 | 8 | 턱 · 막대 · 의자 다리 넘기 |
| [E38_chair_gap_v0.9_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-obstacle/E38_chair_gap_v0.9_sim.mp4) | E38 | chair_gap_v0.9 | 시뮬 화면 | 8 | 턱 · 막대 · 의자 다리 넘기 |
| [E38_chair_tip_v0.9_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-obstacle/E38_chair_tip_v0.9_sim.mp4) | E38 | chair_tip_v0.9 | 시뮬 화면 | 7 | 턱 · 막대 · 의자 다리 넘기 |
| [E38_flat_v0.4_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-obstacle/E38_flat_v0.4_sim.mp4) | E38 | flat_v0.4 | 시뮬 화면 | 10 | 턱 · 막대 · 의자 다리 넘기 |
| [E38_flat_v0.9_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-obstacle/E38_flat_v0.9_sim.mp4) | E38 | flat_v0.9 | 시뮬 화면 | 6 | 턱 · 막대 · 의자 다리 넘기 |
| [E39_B012D_1_1_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-obstacle/E39_B012D_1_1_sim.mp4) | E39 | B012D_1_1 | 시뮬 화면 | 41 | 안 B 0.12 + DWA 연결 |
| [E39_B012D_2_2_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-obstacle/E39_B012D_2_2_sim.mp4) | E39 | B012D_2_2 | 시뮬 화면 | 79 | 안 B 0.12 + DWA 연결 |
| [E39_RAY_C4_1_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-obstacle/E39_RAY_C4_1_sim.mp4) | E39 | RAY_C4_1 | 시뮬 화면 | 36 | 광선 라이다만 입력 |
| [E39_RAY_C4_2_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-obstacle/E39_RAY_C4_2_sim.mp4) | E39 | RAY_C4_2 | 시뮬 화면 | 38 | 광선 라이다만 입력 |
| [E41_C2_W0_1_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-obstacle/E41_C2_W0_1_sim.mp4) | E41 | C2_W0_1 | 시뮬 화면 | 40 |  |
| [E41_C2_W0_1_web.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-obstacle/E41_C2_W0_1_web.mp4) | E41 | C2_W0_1 | 관제 웹 | 53 |  |
| [E41_C4_W0_1_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-obstacle/E41_C4_W0_1_sim.mp4) | E41 | C4_W0_1 | 시뮬 화면 | 44 |  |
| [E41_C4_W0_1_web.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-obstacle/E41_C4_W0_1_web.mp4) | E41 | C4_W0_1 | 관제 웹 | 59 |  |
| [E41_C4_W0_2_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-obstacle/E41_C4_W0_2_sim.mp4) | E41 | C4_W0_2 | 시뮬 화면 | 29 |  |
| [E41_C4_W0_2_web.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-obstacle/E41_C4_W0_2_web.mp4) | E41 | C4_W0_2 | 관제 웹 | 43 |  |
| [E41_C4_W0_3_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-obstacle/E41_C4_W0_3_sim.mp4) | E41 | C4_W0_3 | 시뮬 화면 | 35 |  |
| [E41_C4_W0_3_web.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-obstacle/E41_C4_W0_3_web.mp4) | E41 | C4_W0_3 | 관제 웹 | 47 |  |
| [E41_C4_W3_1_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-obstacle/E41_C4_W3_1_sim.mp4) | E41 | C4_W3_1 | 시뮬 화면 | 42 |  |
| [E41_C4_W3_1_web.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-obstacle/E41_C4_W3_1_web.mp4) | E41 | C4_W3_1 | 관제 웹 | 56 |  |
| [E41_C4_W6_1_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-obstacle/E41_C4_W6_1_sim.mp4) | E41 | C4_W6_1 | 시뮬 화면 | 42 |  |
| [E41_C4_W6_1_web.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-obstacle/E41_C4_W6_1_web.mp4) | E41 | C4_W6_1 | 관제 웹 | 56 |  |
| [E41_compare_C4_compare.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-obstacle/E41_compare_C4_compare.mp4) | E41 | compare_C4 | 비교 영상 | 32 |  |
| [E41_pre_C4_W0_1_chrome2_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-obstacle/E41_pre_C4_W0_1_chrome2_sim.mp4) | E41 | pre_C4_W0_1_chrome2 | 시뮬 화면 | 35 | ⚠ 비교에서 뺀 주행 (크롬 2개 조건) |
| [E41_pre_C4_W0_1_chrome2_web.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-obstacle/E41_pre_C4_W0_1_chrome2_web.mp4) | E41 | pre_C4_W0_1_chrome2 | 관제 웹 | 50 | ⚠ 비교에서 뺀 주행 (크롬 2개 조건) |

### 14.6 걷기 · 자세 — [`docs-videos-walk`](https://github.com/qownsdud/ares/releases/tag/docs-videos-walk)

| 파일 | 실험 | 주행 | 종류 | 원본 길이 [s] | 비고 |
|---|---|---|---|---|---|
| [E-1216stand_cand_policy_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-walk/E-1216stand_cand_policy_sim.mp4) | 1216stand | cand_policy | 시뮬 화면 | 213 | 전체 임무, 후보 확인 정지 |
| [E-1216stand_code_policy_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-walk/E-1216stand_code_policy_sim.mp4) | 1216stand | code_policy | 시뮬 화면 | 34 | 코드의 policy 모드 |
| [E-1216stand_cur_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-walk/E-1216stand_cur_sim.mp4) | 1216stand | cur | 시뮬 화면 | 32 | freeze |
| [E-1216stand_pol_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-walk/E-1216stand_pol_sim.mp4) | 1216stand | pol | 시뮬 화면 | 35 | policy |
| [E-1216stand_policy_C4_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-walk/E-1216stand_policy_C4_sim.mp4) | 1216stand | policy_C4 | 시뮬 화면 | 30 | stand-mode policy 로 C4 |
| [E34_01_team_code_flat_vs_rough_compare.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-walk/E34_01_team_code_flat_vs_rough_compare.mp4) | E34 | 01_team_code_flat_vs_rough | 비교 영상 | 19 |  |
| [E34_02_team_vs_ours_flat_sprint_compare.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-walk/E34_02_team_vs_ours_flat_sprint_compare.mp4) | E34 | 02_team_vs_ours_flat_sprint | 비교 영상 | 19 |  |
| [E34_03_team_vs_ours_rough_fast_compare.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-walk/E34_03_team_vs_ours_rough_fast_compare.mp4) | E34 | 03_team_vs_ours_rough_fast | 비교 영상 | 19 |  |
| [E34_04_gait_mixed74k_vs_rough_fast_compare.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-walk/E34_04_gait_mixed74k_vs_rough_fast_compare.mp4) | E34 | 04_gait_mixed74k_vs_rough_fast | 비교 영상 | 165 |  |
| [E34_05_gait_mixed74k_vs_flat_sprint_compare.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-walk/E34_05_gait_mixed74k_vs_flat_sprint_compare.mp4) | E34 | 05_gait_mixed74k_vs_flat_sprint | 비교 영상 | 210 |  |
| [E34_06_mission_seed1_mixed74k_4x_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-walk/E34_06_mission_seed1_mixed74k_4x_sim.mp4) | E34 | 06_mission_seed1_mixed74k_4x | 시뮬 화면 | 68 |  |
| [E34_07_mission_seed1_rough_fast_4x_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-walk/E34_07_mission_seed1_rough_fast_4x_sim.mp4) | E34 | 07_mission_seed1_rough_fast_4x | 시뮬 화면 | 42 |  |
| [E34_m_mixed74k_s1_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-walk/E34_m_mixed74k_s1_sim.mp4) | E34 | m_mixed74k_s1 | 시뮬 화면 | 356 |  |
| [E34_m_mixed74k_s2_sim_x4.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-walk/E34_m_mixed74k_s2_sim_x4.mp4) | E34 | m_mixed74k_s2 | 시뮬 화면 | 932 |  · 4배속 사본 |
| [E34_m_mixed74k_s3_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-walk/E34_m_mixed74k_s3_sim.mp4) | E34 | m_mixed74k_s3 | 시뮬 화면 | 299 |  |
| [E34_m_rough_fast_s1_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-walk/E34_m_rough_fast_s1_sim.mp4) | E34 | m_rough_fast_s1 | 시뮬 화면 | 242 |  |
| [E34_m_rough_fast_s2_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-walk/E34_m_rough_fast_s2_sim.mp4) | E34 | m_rough_fast_s2 | 시뮬 화면 | 191 |  |
| [E34_m_rough_fast_s3_sim_x4.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-walk/E34_m_rough_fast_s3_sim_x4.mp4) | E34 | m_rough_fast_s3 | 시뮬 화면 | 956 |  · 4배속 사본 |
| [E34_s1_team_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-walk/E34_s1_team_sim.mp4) | E34 | s1_team | 시뮬 화면 | 19 |  |
| [E34_s1r_team_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-walk/E34_s1r_team_sim.mp4) | E34 | s1r_team | 시뮬 화면 | 19 |  |
| [E34_s2_flat_team_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-walk/E34_s2_flat_team_sim.mp4) | E34 | s2_flat_team | 시뮬 화면 | 19 |  |
| [E34_s2_mixed_team_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-walk/E34_s2_mixed_team_sim.mp4) | E34 | s2_mixed_team | 시뮬 화면 | 19 |  |
| [E34_s2_rough_team_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-walk/E34_s2_rough_team_sim.mp4) | E34 | s2_rough_team | 시뮬 화면 | 19 |  |
| [E34_s3_flat_sprint_debris_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-walk/E34_s3_flat_sprint_debris_sim.mp4) | E34 | s3_flat_sprint_debris | 시뮬 화면 | 130 |  |
| [E34_s3_flat_sprint_flat_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-walk/E34_s3_flat_sprint_flat_sim.mp4) | E34 | s3_flat_sprint_flat | 시뮬 화면 | 77 |  |
| [E34_s3_mixed74k_debris_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-walk/E34_s3_mixed74k_debris_sim.mp4) | E34 | s3_mixed74k_debris | 시뮬 화면 | 74 |  |
| [E34_s3_mixed74k_flat_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-walk/E34_s3_mixed74k_flat_sim.mp4) | E34 | s3_mixed74k_flat | 시뮬 화면 | 77 |  |
| [E34_s3_rough_fast_debris_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-walk/E34_s3_rough_fast_debris_sim.mp4) | E34 | s3_rough_fast_debris | 시뮬 화면 | 83 |  |
| [E34_s3_rough_fast_flat_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-walk/E34_s3_rough_fast_flat_sim.mp4) | E34 | s3_rough_fast_flat | 시뮬 화면 | 77 |  |
| [E34_s3_rough_grip_flat_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-walk/E34_s3_rough_grip_flat_sim.mp4) | E34 | s3_rough_grip_flat | 시뮬 화면 | 77 |  |

### 14.7 YOLO · 사람 위치 — [`docs-videos-yolo`](https://github.com/qownsdud/ares/releases/tag/docs-videos-yolo)

| 파일 | 실험 | 주행 | 종류 | 원본 길이 [s] | 비고 |
|---|---|---|---|---|---|
| [E16_S6_finetuned_A_film_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-yolo/E16_S6_finetuned_A_film_sim.mp4) | E16 | S6_finetuned_A_film | 시뮬 화면 | 399 |  |
| [E16_S6_finetuned_lying_full_run1_edit.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-yolo/E16_S6_finetuned_lying_full_run1_edit.mp4) | E16 | S6_finetuned_lying_full_run1 | 편집본 (Isaac + 웹, 4배속) | 100 | Release int4-night2-20261213 원본 |
| [E16_S6_pose_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-yolo/E16_S6_pose_sim.mp4) | E16 | S6_pose | 시뮬 화면 | 5 |  |

### 14.8 열화상 — [`docs-videos-thermal`](https://github.com/qownsdud/ares/releases/tag/docs-videos-thermal)

| 파일 | 실험 | 주행 | 종류 | 원본 길이 [s] | 비고 |
|---|---|---|---|---|---|
| [E-1216thermal_check5_fire_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-thermal/E-1216thermal_check5_fire_sim.mp4) | 1216thermal | check5_fire | 시뮬 화면 | 343 | 원래 불 점 구름 전체 (RTF 0.44) |
| [E-1216thermal_check5_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-thermal/E-1216thermal_check5_sim.mp4) | 1216thermal | check5 | 시뮬 화면 | 343 | --thermal |
| [E-1216thermal_cmp_a_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-thermal/E-1216thermal_cmp_a_sim.mp4) | 1216thermal | cmp_a | 시뮬 화면 | 223 | 고정 300점 불 + 열화상 |
| [E-1216thermal_teammate_script_t1_fix_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-thermal/E-1216thermal_teammate_script_t1_fix_sim.mp4) | 1216thermal | teammate_script_t1_fix | 시뮬 화면 | 20 | 팀원 스크립트로 병원 불 확인 |
| [E-1216thermal_teammate_script_t1_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-thermal/E-1216thermal_teammate_script_t1_sim.mp4) | 1216thermal | teammate_script_t1 | 시뮬 화면 | 25 | 팀원 스크립트로 병원 불 확인 |
| [E-1216thermal_wispy_empty_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-thermal/E-1216thermal_wispy_empty_sim.mp4) | 1216thermal | wispy_empty | 시뮬 화면 | 6 | 빈 바닥 WispyFire (불꽃 보임) |
| [E-1216thermal_wispy_hosp2_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-thermal/E-1216thermal_wispy_hosp2_sim.mp4) | 1216thermal | wispy_hosp2 | 시뮬 화면 | 20 | 병원 로비 불 자리 고정 시점 |
| [E-1216thermal_wispy_hosp4_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-thermal/E-1216thermal_wispy_hosp4_sim.mp4) | 1216thermal | wispy_hosp4 | 시뮬 화면 | 20 | 병원 로비 불 자리 고정 시점 |
| [E-1216thermal_wispy_hosp5_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-thermal/E-1216thermal_wispy_hosp5_sim.mp4) | 1216thermal | wispy_hosp5 | 시뮬 화면 | 20 | 병원 로비 불 자리 고정 시점 |

### 14.9 두 PC · 실행 · 전체 주행 — [`docs-videos-run`](https://github.com/qownsdud/ares/releases/tag/docs-videos-run)

| 파일 | 실험 | 주행 | 종류 | 원본 길이 [s] | 비고 |
|---|---|---|---|---|---|
| [E-1215version2_isaac_part2_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-run/E-1215version2_isaac_part2_sim.mp4) | 1215version2 | isaac_part2 | 시뮬 화면 | 585 | version2 전체 주행 |
| [E-1215version2_isaac_sim_x4.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-run/E-1215version2_isaac_sim_x4.mp4) | 1215version2 | isaac | 시뮬 화면 | 1206 | version2 전체 주행 · 4배속 사본 |
| [E19_S8_split_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-run/E19_S8_split_sim.mp4) | E19 | S8_split | 시뮬 화면 | 352 |  |
| [E19_S8_two_sessions_full_run1_edit.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-run/E19_S8_two_sessions_full_run1_edit.mp4) | E19 | S8_two_sessions_full_run1 | 편집본 (Isaac + 웹, 4배속) | 88 | Release int4-night2-20261213 원본 |
| [E23_S12_launch_two_sessions_edit.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-run/E23_S12_launch_two_sessions_edit.mp4) | E23 | S12_launch_two_sessions | 편집본 (Isaac + 웹, 4배속) | 74 | Release int4-night2-20261213 원본 |
| [E23_S12_split_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-run/E23_S12_split_sim.mp4) | E23 | S12_split | 시뮬 화면 | 294 |  |

### 14.10 번호 전 (12/11 ~ 12/12 첫 통합) — [`docs-videos-early`](https://github.com/qownsdud/ares/releases/tag/docs-videos-early)

| 파일 | 실험 | 주행 | 종류 | 원본 길이 [s] | 비고 |
|---|---|---|---|---|---|
| [E-1212_nav2_robot1_try1_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-early/E-1212_nav2_robot1_try1_sim.mp4) | 1212 | nav2_robot1_try1 | 시뮬 화면 | 250 |  |
| [E-1212_nav2_robot1_try2_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-early/E-1212_nav2_robot1_try2_sim.mp4) | 1212 | nav2_robot1_try2 | 시뮬 화면 | 197 |  |
| [E-1212_nav2_robot1_try3_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-early/E-1212_nav2_robot1_try3_sim.mp4) | 1212 | nav2_robot1_try3 | 시뮬 화면 | 209 |  |
| [E-1212_nav2_robot1_try4_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-early/E-1212_nav2_robot1_try4_sim.mp4) | 1212 | nav2_robot1_try4 | 시뮬 화면 | 167 |  |
| [E-1212_scenes_01_sag_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-early/E-1212_scenes_01_sag_sim.mp4) | 1212 | scenes_01_sag | 시뮬 화면 | 12 |  |
| [E-1212_scenes_02_shake_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-early/E-1212_scenes_02_shake_sim.mp4) | 1212 | scenes_02_shake | 시뮬 화면 | 20 |  |
| [E-1212_scenes_03_stable_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-early/E-1212_scenes_03_stable_sim.mp4) | 1212 | scenes_03_stable | 시뮬 화면 | 15 |  |
| [E-1212_scenes_05_skiparc_stop_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-early/E-1212_scenes_05_skiparc_stop_sim.mp4) | 1212 | scenes_05_skiparc_stop | 시뮬 화면 | 12 |  |
| [E-1212_scenes_06_turn_freeze_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-early/E-1212_scenes_06_turn_freeze_sim.mp4) | 1212 | scenes_06_turn_freeze | 시뮬 화면 | 15 |  |
| [E-1212_scenes_07_walk_turn_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-early/E-1212_scenes_07_walk_turn_sim.mp4) | 1212 | scenes_07_walk_turn | 시뮬 화면 | 15 |  |
| [E-1212_scenes_cmp_stand_1vs3_compare.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-early/E-1212_scenes_cmp_stand_1vs3_compare.mp4) | 1212 | scenes_cmp_stand_1vs3 | 비교 영상 | 15 |  |
| [E-1212_scenes_cmp_stand_2vs3_compare.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-early/E-1212_scenes_cmp_stand_2vs3_compare.mp4) | 1212 | scenes_cmp_stand_2vs3 | 비교 영상 | 15 |  |
| [E-1212_scenes_cmp_turn_6vs7_compare.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-early/E-1212_scenes_cmp_turn_6vs7_compare.mp4) | 1212 | scenes_cmp_turn_6vs7 | 비교 영상 | 15 |  |
| [E-1212_scenes_nav2_avoid_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-early/E-1212_scenes_nav2_avoid_sim.mp4) | 1212 | scenes_nav2_avoid | 시뮬 화면 | 24 |  |
| [E-1212_scenes_raw_s1_sag_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-early/E-1212_scenes_raw_s1_sag_sim.mp4) | 1212 | scenes_raw_s1_sag | 시뮬 화면 | 15 | 잘라 쓴 장면의 원본 |
| [E-1212_scenes_raw_s2_shake_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-early/E-1212_scenes_raw_s2_shake_sim.mp4) | 1212 | scenes_raw_s2_shake | 시뮬 화면 | 20 | 잘라 쓴 장면의 원본 |
| [E-1212_scenes_raw_s3_stable_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-early/E-1212_scenes_raw_s3_stable_sim.mp4) | 1212 | scenes_raw_s3_stable | 시뮬 화면 | 20 | 잘라 쓴 장면의 원본 |
| [E-1212_scenes_raw_s4_fall_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-early/E-1212_scenes_raw_s4_fall_sim.mp4) | 1212 | scenes_raw_s4_fall | 시뮬 화면 | 66 | 잘라 쓴 장면의 원본 |
| [E-1212_scenes_raw_s5_skiparc_stop_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-early/E-1212_scenes_raw_s5_skiparc_stop_sim.mp4) | 1212 | scenes_raw_s5_skiparc_stop | 시뮬 화면 | 12 | 잘라 쓴 장면의 원본 |
| [E-1212_scenes_raw_s6_turn_freeze_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-early/E-1212_scenes_raw_s6_turn_freeze_sim.mp4) | 1212 | scenes_raw_s6_turn_freeze | 시뮬 화면 | 121 | 잘라 쓴 장면의 원본 |
| [E-1212_scenes_raw_s7_walk_turn_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-early/E-1212_scenes_raw_s7_walk_turn_sim.mp4) | 1212 | scenes_raw_s7_walk_turn | 시뮬 화면 | 15 | 잘라 쓴 장면의 원본 |
| [E-1212_web_B_find_and_support_x3_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-early/E-1212_web_B_find_and_support_x3_sim.mp4) | 1212 | web_B_find_and_support_x3 | 시뮬 화면 | 30 |  |
| [E-1212_web_B_full_patrol_x56_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-early/E-1212_web_B_full_patrol_x56_sim.mp4) | 1212 | web_B_full_patrol_x56 | 시뮬 화면 | 29 |  |
| [E-1212int4_out_01_baseline_1robot_edit.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-early/E-1212int4_out_01_baseline_1robot_edit.mp4) | 1212int4 | out_01_baseline_1robot | 편집본 | 100 | 12/12 int4 첫 통합 (2 로봇) |
| [E-1212int4_out_02_two_robots_walk_edit.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-early/E-1212int4_out_02_two_robots_walk_edit.mp4) | 1212int4 | out_02_two_robots_walk | 편집본 | 35 | 12/12 int4 첫 통합 (2 로봇) |
| [E-1212int4_out_03_robot1_explore_map_edit.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-early/E-1212int4_out_03_robot1_explore_map_edit.mp4) | 1212int4 | out_03_robot1_explore_map | 편집본 | 241 | 12/12 int4 첫 통합 (2 로봇) |
| [E-1212int4_out_04_robot2_nav2_on_map_edit.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-early/E-1212int4_out_04_robot2_nav2_on_map_edit.mp4) | 1212int4 | out_04_robot2_nav2_on_map | 편집본 | 120 | 12/12 int4 첫 통합 (2 로봇) |
| [E-1212int4_out_05_full_scenario_run5d_edit.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-early/E-1212int4_out_05_full_scenario_run5d_edit.mp4) | 1212int4 | out_05_full_scenario_run5d | 편집본 | 395 | 12/12 int4 첫 통합 (2 로봇) |
| [E-1212int4_out_05_full_scenario_run6_edit.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-early/E-1212int4_out_05_full_scenario_run6_edit.mp4) | 1212int4 | out_05_full_scenario_run6 | 편집본 | 451 | 12/12 int4 첫 통합 (2 로봇) |
| [E-1212int4_out_05_full_scenario_run7_edit.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-early/E-1212int4_out_05_full_scenario_run7_edit.mp4) | 1212int4 | out_05_full_scenario_run7 | 편집본 | 300 | 12/12 int4 첫 통합 (2 로봇) |
| [E-1212int4_out_05_full_scenario_run8_edit.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-early/E-1212int4_out_05_full_scenario_run8_edit.mp4) | 1212int4 | out_05_full_scenario_run8 | 편집본 | 335 | 12/12 int4 첫 통합 (2 로봇) |
| [E-1212int4_out_06_problem_fall_on_stop_edit.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-early/E-1212int4_out_06_problem_fall_on_stop_edit.mp4) | 1212int4 | out_06_problem_fall_on_stop | 편집본 | 27 | 12/12 int4 첫 통합 (2 로봇) |
| [E-1212int4_out_06_problem_goal_in_narrow_gap_edit.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-early/E-1212int4_out_06_problem_goal_in_narrow_gap_edit.mp4) | 1212int4 | out_06_problem_goal_in_narrow_gap | 편집본 | 35 | 12/12 int4 첫 통합 (2 로봇) |
| [E-1212int4_out_06_problem_phantom_wall_edit.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-early/E-1212int4_out_06_problem_phantom_wall_edit.mp4) | 1212int4 | out_06_problem_phantom_wall | 편집본 | 43 | 12/12 int4 첫 통합 (2 로봇) |
| [E-1212int4_out_06_problem_stuck_on_debris_edit.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-early/E-1212int4_out_06_problem_stuck_on_debris_edit.mp4) | 1212int4 | out_06_problem_stuck_on_debris | 편집본 | 44 | 12/12 int4 첫 통합 (2 로봇) |
| [E-1212int4_raw_01_baseline_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-early/E-1212int4_raw_01_baseline_sim.mp4) | 1212int4 | raw_01_baseline | 시뮬 화면 | 100 | 12/12 int4 첫 통합 (2 로봇) |
| [E-1212int4_raw_02_walk_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-early/E-1212int4_raw_02_walk_sim.mp4) | 1212int4 | raw_02_walk | 시뮬 화면 | 35 | 12/12 int4 첫 통합 (2 로봇) |
| [E-1212int4_raw_03_explore_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-early/E-1212int4_raw_03_explore_sim.mp4) | 1212int4 | raw_03_explore | 시뮬 화면 | 241 | 12/12 int4 첫 통합 (2 로봇) |
| [E-1212int4_raw_04_nav2_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-early/E-1212int4_raw_04_nav2_sim.mp4) | 1212int4 | raw_04_nav2 | 시뮬 화면 | 120 | 12/12 int4 첫 통합 (2 로봇) |
| [E-1212int4_raw_run0_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-early/E-1212int4_raw_run0_sim.mp4) | 1212int4 | raw_run0 | 시뮬 화면 | 306 | 12/12 int4 첫 통합 (2 로봇) |
| [E-1212int4_raw_run1_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-early/E-1212int4_raw_run1_sim.mp4) | 1212int4 | raw_run1 | 시뮬 화면 | 539 | 12/12 int4 첫 통합 (2 로봇) |
| [E-1212int4_raw_run2_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-early/E-1212int4_raw_run2_sim.mp4) | 1212int4 | raw_run2 | 시뮬 화면 | 365 | 12/12 int4 첫 통합 (2 로봇) |
| [E-1212int4_raw_run3_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-early/E-1212int4_raw_run3_sim.mp4) | 1212int4 | raw_run3 | 시뮬 화면 | 363 | 12/12 int4 첫 통합 (2 로봇) |
| [E-1212int4_raw_run4_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-early/E-1212int4_raw_run4_sim.mp4) | 1212int4 | raw_run4 | 시뮬 화면 | 305 | 12/12 int4 첫 통합 (2 로봇) |
| [E-1212int4_raw_run5_sim_x4.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-early/E-1212int4_raw_run5_sim_x4.mp4) | 1212int4 | raw_run5 | 시뮬 화면 | 622 | 12/12 int4 첫 통합 (2 로봇) · 4배속 사본 |
| [E-1212int4_raw_run5b_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-early/E-1212int4_raw_run5b_sim.mp4) | 1212int4 | raw_run5b | 시뮬 화면 | 508 | 12/12 int4 첫 통합 (2 로봇) |
| [E-1212int4_raw_run5c_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-early/E-1212int4_raw_run5c_sim.mp4) | 1212int4 | raw_run5c | 시뮬 화면 | 286 | 12/12 int4 첫 통합 (2 로봇) |
| [E-1212int4_raw_run5d_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-early/E-1212int4_raw_run5d_sim.mp4) | 1212int4 | raw_run5d | 시뮬 화면 | 395 | 12/12 int4 첫 통합 (2 로봇) |
| [E-1212int4_raw_run6_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-early/E-1212int4_raw_run6_sim.mp4) | 1212int4 | raw_run6 | 시뮬 화면 | 451 | 12/12 int4 첫 통합 (2 로봇) |
| [E-1212int4_raw_run7_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-early/E-1212int4_raw_run7_sim.mp4) | 1212int4 | raw_run7 | 시뮬 화면 | 300 | 12/12 int4 첫 통합 (2 로봇) |
| [E-1212int4_raw_run8_sim.mp4](https://github.com/qownsdud/ares/releases/download/docs-videos-early/E-1212int4_raw_run8_sim.mp4) | 1212int4 | raw_run8 | 시뮬 화면 | 335 | 12/12 int4 첫 통합 (2 로봇) |

### 14.11 올리지 않은 영상

| 원본 | 이유 |
|---|---|
| `~/ares_logs/day_1216/thermal/wispy_hosp3/hosp.mp4` | 깨짐 아님, 처음부터 끝까지 검은 화면 (밝기 16 고정) |
| `~/ares_logs/night_1215/rel/chair_C4_side_by_side.mp4` | 중복 (night_1215/dwa/batchV 와 같은 파일) |
| `~/ares_logs/night_1215/rel/turn_C2_side_by_side.mp4` | 중복 (night_1215/dwa/batchV 와 같은 파일) |
| `~/ares_media/20261212_140333_web_B/isaac.mp4` | 중복 (같은 폴더 isaac.mkv 의 압축본, 전체 화면 녹화) |
| `~/ares_media/20261212_140333_web_B/web.mp4` | 중복 (같은 폴더 web.mkv 의 압축본) |
| `~/ares_media/20261212_140916_web_A/isaac.mp4` | 중복 (같은 폴더 isaac.mkv 의 압축본, 전체 화면 녹화) |
| `~/ares_media/20261212_140916_web_A/web.mp4` | 중복 (같은 폴더 web.mkv 의 압축본) |
| `~/ares_media/20261212_141043_web_B/isaac.mp4` | 중복 (같은 폴더 isaac.mkv 의 압축본, 전체 화면 녹화) |
| `~/ares_media/20261212_141043_web_B/web.mp4` | 중복 (같은 폴더 web.mkv 의 압축본) |
| `~/ares_media/20261212_142602_web_B/isaac.mp4` | 중복 (같은 폴더 isaac.mkv 의 압축본, 전체 화면 녹화) |
| `~/ares_media/20261212_142913_web_B/isaac.mp4` | 중복 (같은 폴더 isaac.mkv 의 압축본, 전체 화면 녹화) |
| `~/ares_media/20261212_143056_web_B/isaac.mp4` | 중복 (같은 폴더 isaac.mkv 의 압축본, 전체 화면 녹화) |
| `~/ares_media/20261212_143244_web_B/isaac.mp4` | 중복 (같은 폴더 isaac.mkv 의 압축본, 전체 화면 녹화) |
| `~/ares_media/20261212_143509_web_B/isaac.mp4` | 중복 (같은 폴더 isaac.mkv 의 압축본, 전체 화면 녹화) |
| `~/ares_media/20261212_144823_web_B/isaac.mp4` | 중복 (같은 폴더 isaac.mkv 의 압축본, 전체 화면 녹화) |
| `~/ares_media/20261212_151209_web_B/isaac.mp4` | 중복 (같은 폴더 isaac.mkv 의 압축본, 전체 화면 녹화) |
| `~/ares_media/20261212_151559_web_B/isaac.mp4` | 중복 (같은 폴더 isaac.mkv 의 압축본, 전체 화면 녹화) |
| `~/ares_media/20261212_151929_web_B/isaac.mp4` | 중복 (같은 폴더 isaac.mkv 의 압축본, 전체 화면 녹화) |
| `~/ares_media/int4/raw/01_test10s.mp4` | 시험 녹화 (10초) |
| `~/ares_media/int4/raw/03c.mp4` | 중복 (out/03_robot1_explore_map 과 같은 파일) |
| `~/ares_media/int4slam_release/E07_shadow3_isaac_slam_x4.mp4` | 중복 (ares_media/int4slam/E07_slam_lidar 와 같은 파일) |
| `~/ares_media/report/site/img/cmp_stand_2vs3.mp4` | 중복 (ares_media/20261212_* 와 같은 파일) |
| `~/ares_media/report/site/img/cmp_turn_6vs7.mp4` | 중복 (ares_media/20261212_* 와 같은 파일) |
| `~/ares_media/report/site/img/find_and_support_x3.mp4` | 중복 (ares_media/20261212_* 와 같은 파일) |
| `~/ares_media/report/site/img/full_patrol_x56.mp4` | 중복 (ares_media/20261212_* 와 같은 파일) |
| `~/ares_media/report/site/img/nav2_avoid.mp4` | 중복 (ares_media/20261212_* 와 같은 파일) |
| `~/ares_media/20261212_131001_stop_compare/raw/off/full.mkv` | [확인 필요, 다음에 따로] 전체 화면 녹화 (다른 창이 찍힘, 12/12 보고서에서도 뺌) |
| `~/ares_media/20261212_131001_stop_compare/raw/skip_arc/full.mkv` | [확인 필요, 다음에 따로] 전체 화면 녹화 (다른 창이 찍힘, 12/12 보고서에서도 뺌) |
| `~/ares_media/20261212_131001_stop_compare/raw/skip_arc_occluded/full.mkv` | [확인 필요, 다음에 따로] 전체 화면 녹화 (다른 창이 찍힘, 12/12 보고서에서도 뺌) |
| `~/ares_media/20261212_135000_scenes/cmp_stop_4vs5.mp4` | [확인 필요, 다음에 따로] 전체 화면 녹화에서 만든 것 (12/12 보고서에서 뺌) |
| `~/ares_media/20261212_140333_web_B/isaac.mkv` | [확인 필요, 다음에 따로] 전체 화면 녹화 (1440x900, 다른 창이 찍혔을 수 있음) |
| `~/ares_media/20261212_140333_web_B/web.mkv` | [확인 필요, 다음에 따로] 공개 전 확인 필요 (12/12 웹 이벤트 창에 개인 폴더 경로가 보인 적 있음) |
| `~/ares_media/20261212_140916_web_A/isaac.mkv` | [확인 필요, 다음에 따로] 전체 화면 녹화 (1440x900, 다른 창이 찍혔을 수 있음) |
| `~/ares_media/20261212_140916_web_A/web.mkv` | [확인 필요, 다음에 따로] 공개 전 확인 필요 (12/12 웹 이벤트 창에 개인 폴더 경로가 보인 적 있음) |
| `~/ares_media/20261212_141043_web_B/isaac.mkv` | [확인 필요, 다음에 따로] 전체 화면 녹화 (1440x900, 다른 창이 찍혔을 수 있음) |
| `~/ares_media/20261212_141043_web_B/web.mkv` | [확인 필요, 다음에 따로] 공개 전 확인 필요 (12/12 웹 이벤트 창에 개인 폴더 경로가 보인 적 있음) |
| `~/ares_media/20261212_142602_web_B/isaac.mkv` | [확인 필요, 다음에 따로] 전체 화면 녹화 (1440x900, 다른 창이 찍혔을 수 있음) |
| `~/ares_media/20261212_142913_web_B/isaac.mkv` | [확인 필요, 다음에 따로] 전체 화면 녹화 (1440x900, 다른 창이 찍혔을 수 있음) |
| `~/ares_media/20261212_143056_web_B/isaac.mkv` | [확인 필요, 다음에 따로] 전체 화면 녹화 (1440x900, 다른 창이 찍혔을 수 있음) |
| `~/ares_media/20261212_143244_web_B/isaac.mkv` | [확인 필요, 다음에 따로] 전체 화면 녹화 (1440x900, 다른 창이 찍혔을 수 있음) |
| `~/ares_media/20261212_143509_web_B/isaac.mkv` | [확인 필요, 다음에 따로] 전체 화면 녹화 (1440x900, 다른 창이 찍혔을 수 있음) |
| `~/ares_media/20261212_144823_web_B/isaac.mkv` | [확인 필요, 다음에 따로] 전체 화면 녹화 (1440x900, 다른 창이 찍혔을 수 있음) |
| `~/ares_media/20261212_151209_web_B/isaac.mkv` | [확인 필요, 다음에 따로] 전체 화면 녹화 (1440x900, 다른 창이 찍혔을 수 있음) |
| `~/ares_media/20261212_151559_web_B/isaac.mkv` | [확인 필요, 다음에 따로] 전체 화면 녹화 (1440x900, 다른 창이 찍혔을 수 있음) |
| `~/ares_media/20261212_151929_web_B/isaac.mkv` | [확인 필요, 다음에 따로] 전체 화면 녹화 (1440x900, 다른 창이 찍혔을 수 있음) |

영상이 아예 없는 실험: E00~E06, E08~E11 (오프라인 분석 · 녹화 끔), E18, E21, E22, E28, E29, E37 (그림만), E30, E43 (E41 주행 영상을 씀), 12/16 두 PC, 12/16 Nav2 귀환. E34 의 Release `policy-20261214` 영상은 `ares_logs/policy/up/` 사본으로 올림.
