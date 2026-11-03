# LoRR 2026 실험 로그

| 날짜 | 브랜치/태그 | 변경 | 인스턴스 | 결과(tasks, excess_wait) | 비고 |
|---|---|---|---|---|---|
| 2026-07-10 | track/execution @ M1.1 (exec-v1) | delay-aware 절단 + 짧은지연 스킵 | 스트레스 9종 ×3 | rand BU +14~26%, PG +16.3%, room PG +11.3%, cnt10 회귀 해결, 오류 0 | 제출 후보 |
| 2026-07-10 | track/execution @ M2+M3 (exec-v2) | 적응형 horizon + lazy-BTPG 추월(잔여≥3×mc, 경로서로소) | 스트레스 9종+3종 ×3 | rand BU +8~10%, room pg2 회귀해소(+1.1%), 오류 0. M2는 로컬 중립(서버 헤지) | 제출 후보 갱신 |
| 2026-07-11 | track/execution @ exec-v2 (서버, ID 6a518a36) | Execution 트랙 제출 | 서버 11종 | 총 3.589 (+0.039 vs 기본): maze-B +18.7%, maze-A +9.0%, iron +1.8% / **fulfill-C -16.4%**, ful-A/B -1.5/-2.9% | 우회 가능 맵은 승리, 1칸 통로 창고는 절단 역효과 → 창고 게이팅 필요 |
| 2026-07-11 | track/execution @ exec-v3 | 창고 freeze 게이팅 | fulfill 3구성 ×2 (4000틱) | 기본 +1.8%(was -2.4%), modG -0.3%(was -4.1%), hvyU +10.9% 유지, 오류 0 | 서버 fulfill 회귀 수정. R맵 게이팅으로 대체 예정 |
| 2026-07-11 | track/execution @ exec-v4 | R맵 게이팅 (Tarjan 브리지, 셀별 우회가능성) | fulfill 3구성 ×2 + ab2 9종 ×3 | 창고=hardcoded-off와 동등(-0.3/+4.7/-1.3%), 개방맵=always와 동등(전부 노이즈 내), 오류 0 | R-gated≈max(always,never) — 하드코딩 제거, 논문 3.2절 ablation 원형 |
| 2026-07-11 | exec R맵 결함 발견 | 사이클 기준은 공허 (전 맵 95~100% 순환 위) → exec-v4 ≡ always-freeze, 서버 fulfill 회귀 재현 예상 | 맵 분석 | **국소 우회가능성(K=6 볼 재연결)**: maze 92.8/random 98.8/room 98.5% vs 창고 23.6% — 서버 분할과 정확히 일치 | exec-v5 구현, 5시드 검증 중. 논문: 정의 자체가 기여 (우회비용 한계) |
| 2026-07-12? | exec-v4 서버 (ID 6a523e43) | R게이트 v1 (사이클 기준) | 서버 11종 | 총 3.398 (v2 3.589 대비 -0.19): fulfill-C 회귀 예측 적중(0.237), maze-A -34%·room-A -42% 붕괴 / bos·rand-A +12% | 저-R 포켓=태스크 지점 → 최고가치 절단만 스킵. 교훈: 게이팅은 목적지 인식 필요 |
| 2026-07-11 | exec ablation (5시드, 클린) | never/always/R게이트 비교 | 4인스턴스×5시드 | rand: rgate +13.3% vs never · room +6.4% · fulfill 패리티 · maze 노이즈 큼 | rgate2(v5) 오염 재실행 중 — fulfill +10% 신호 검증 |
| 2026-07-11 | exec ablation v5 클린 (스냅샷 바이너리) | 국소R 게이트 vs 양극단 | fulfill/maze ×5시드 | **fulfill: v5가 never +12.2%·always +12.5% (10/10 무패)** · maze: v5>never>always (평균) | R-gated>max(양극단) 창고 성립 — 논문 3.2 핵심 |
| 2026-07-11 | exec-v7 태그 | 비창고=always(서버검증 v2), 창고=국소R게이트 | 검증된 컬럼 조합 (신규런 불필요) | — | Execution 제출 후보. comb-v7 머지 완료 |
| 2026-07-12 | maze 레짐 지도 (4변형×4레짐×3시드) | stock/never/always/rgate | mzA 합성 4레짐 | always 3/4승 (40med +4.0%, 40hvy +5.4%) · rgate는 120hvy만 +6.8% · never는 med에서 -7~9% (깊은 staging 해악) | 리더 +77%는 freeze 공간 밖. cap=1(얕은 커밋) 기각: 108 vs 300 — 재계획 주기 고정이라 불가 |
| 2026-07-12 | C0 실행 손실 분해 (EXECDIAG, 신설 트랙 최초 계측) | 틱별 9-버킷 분류 | maze-A/room-pg2/rand-stressBU 1.5k + fulfill 5k, v7·always 2팔 | **H2(순서 보수성) 전면 반증: stop_empty 0.0~0.1%** / H5 사망 확인 / H1 기아: rand 34.5%·room 38%(LIVE, kept/app 0.35 = 절단 기인) vs maze-A 17.8%·fulfill 17.3%(kept/app 0.91~0.93 = 절단 아님, 플랜/태스크 도착 대기) | C2 무효과 예측(부정결과로 완주), C1은 rand/room/fulfill 겨냥, **maze-A 리더 격차는 실행타이밍 상한(~23%) 밖 → predicted-shaping(C5 계열)만 남음**. v7 vs always 두 팔이 사실상 동일 버킷 = 게이트는 지연 이벤트에서만 분기(정상) |
| 2026-07-12 | W1 스윕 완결 (C1/C2/C3/C5) | exec-v8 구성 판정 | small3 ×3 + fulfill 5k ×3 | **C1 바닥 B=2: rand +7.9%·room +10.7%·maze +1.5% (유일 생존)** / C2 추월일반화: 노이즈(H2 반증 정합) / C3 목적지게이트 m2 +0.8%·m3 +0.0% (v7 게이트로 충분, 부정결과) / **C5 회전주차: 전면 참사 (maze -41~49%, rand -13~34%, room -12%, fulfill+C1 -54%) — NMS 비활성화의 실행트랙 이식 폐기** (주차 에이전트의 처리량 손실 > 혼잡 완화; 스케줄러가 계속 태스크를 주는 구조에서 성립 불가) | exec-v8 = v7 + EXEC_STAGE_FLOOR=2. 산술 전망 3.75~3.85 (게이트 3.81 경계) → W4 fulfill 바닥 이득이 제출 여부 결정. mygo 지문 미해명 잔존 |
