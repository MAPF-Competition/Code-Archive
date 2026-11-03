# LoRR 2026 실험 로그

| 날짜 | 브랜치/태그 | 변경 | 인스턴스 | 결과(tasks, excess_wait) | 비고 |
|---|---|---|---|---|---|
| 2026-07-10 | track/execution @ M0 | 기본 executor 참가자 파일 이식 (파리티) | maze/random/room/fulfill ×3 | maze 137→132±6, rand 697→694±8, room 153→154 (노이즈 내) | 파리티 통과 |
| 2026-07-10 | track/scheduler @ M1 | tail캐시+16×16버킷+전역최소쌍힙, 예산 min(t/2,250ms) | random-400/600t ×1 | 437 vs 419 (+4.3%), serr=0 | 스트레스 매트릭스 예정 |
| 2026-07-10 | track/execution @ M1 | delay-aware tick시뮬 절단+rhat+기구학적 predicted | 스트레스 11종 ×3 | (실행 중) | M0 대비 A/B |
| 2026-07-10 | track/scheduler @ sched-v1 | M1 힙+M2 ALT+창고 디스패치 | 전 7도메인 ×3 | iron +148.6%, orz +33.5%, bos +15.7%, rand/room/maze +10%, fulfill 패리티 | 제출 후보. 혼잡항 γ=0 휴면, 창고는 M4 재배정으로 재도전 |
| 2026-07-10 | track/scheduler @ M4 (sched-v2) | 미개봉 재배정+히스테리시스+레이스 가드(스왑호라이즌, 변경분만 쓰기) | 전 7도메인 ×3 | maze +16.6%, room +17.1%, iron +5.4%, bos +4.5%, rand +3.7%, orz +3.1%, serr=0 | 제출 후보 갱신. 창고는 디스패치 유지(힙+M4 1878 < 기본 1899) |
| 2026-07-10 | track/execution @ M1.1 (exec-v1) | delay-aware 절단 + 짧은지연 스킵 | 스트레스 9종 ×3 | rand BU +14~26%, PG +16.3%, room PG +11.3%, cnt10 회귀 해결, 오류 0 | 제출 후보 |
| 2026-07-10 | track/execution @ M2+M3 (exec-v2) | 적응형 horizon + lazy-BTPG 추월(잔여≥3×mc, 경로서로소) | 스트레스 9종+3종 ×3 | rand BU +8~10%, room pg2 회귀해소(+1.1%), 오류 0. M2는 로컬 중립(서버 헤지) | 제출 후보 갱신 |
| 2026-07-10 | track/scheduler @ sched-v2 대형맵 확인 | (동일) | bos/fulfill/orz/iron ×3 | bos +2.9%, fulfill +6.5%, iron +9.8%, orz +2.2%, serr=0 | sched-v2 전 도메인 확정 |
| 2026-07-10 | track/combined | MyPlanner 복제+ALT 7개소 이식, sched-v2+exec-v2 머지 | orz/random/iron ×3 | (페어드 A/B 실행 중) | 플래너 ALT 효과 측정 |
| 2026-07-10 | track/combined @ comb-v1 | MyPlanner ALT(>2M셀 게이팅)+sched-v2+exec-v2 | orz/iron/random ×3 | iron +3.5~6.5%, orz 0.3%(회귀 제거), random 중립 vs sched-v2 | 제출 후보. orz 플래너 ALT는 FW 반복 고갈로 역효과→게이팅 |
| 2026-07-10 | main @ v3.1.0 (서버) | 기본코드 Combined 제출 (ID 6a51353a) | 서버 실측 11종 | 합계 3.55: bos .407, ful-A .456/B .278/C .286, iron .113, maze .343/.480, orz .131, rand .284, room .332/.440 | 평가 소요 ~6h. 창고 3종=총점의 29%. iron/orz가 최약(리더는 6~7.6×) |
| 2026-07-11 | track/scheduler @ sched-v3 | 창고 디스패치 기본 해제 (장기지평 역전) | fulfill 5000틱 ×2 | 힙+M4 8917 vs 기본 8478 (+5.2%) — 1500틱 판단이 램프업 왜곡이었음 | 서버는 3k-60k틱 → 힙+M4 기본화 |
| 2026-07-11 | track/combined @ epibt-d1 | EPIBT(NMS 2024) src/epibt 벤더링, 맵패밀리 스위치(maze/rand/room/wh→EPIBT, 그 외 폴백), 멀티스텝 Plan(≤5), THREADS=min(24,hc-4) | s600(fulfill s1500) ×1, perr=0 | rand 477 vs 456(+4.6%), maze 74 vs 69(+7.2%), room 134 vs 124(+8.1%), fulfill 1634 vs 1863(−12.3%; 2024마스크 1433<uniform 1529<grid 1634), iron 폴백 s200 17 | 창고 회귀 — D2 lazy HM + D4 마스크 재유도 필요. WH 전처리 38s/RSS 17GB(HM 12GB). EPIBT_DISABLE=1로 A/B 가능 |
| 2026-07-11 | track/execution @ exec-v2 (서버, ID 6a518a36) | Execution 트랙 제출 | 서버 11종 | 총 3.589 (+0.039 vs 기본): maze-B +18.7%, maze-A +9.0%, iron +1.8% / **fulfill-C -16.4%**, ful-A/B -1.5/-2.9% | 우회 가능 맵은 승리, 1칸 통로 창고는 절단 역효과 → 창고 게이팅 필요 |
| 2026-07-11 | track/execution @ exec-v3 | 창고 freeze 게이팅 | fulfill 3구성 ×2 (4000틱) | 기본 +1.8%(was -2.4%), modG -0.3%(was -4.1%), hvyU +10.9% 유지, 오류 0 | 서버 fulfill 회귀 수정. R맵 게이팅으로 대체 예정 |
| 2026-07-11 | track/combined @ comb-v4 | EPIBT maze 전용 확정 + exec-v3 executor 머지 | maze/random/room/stress ×3 (jobs=1) | EPIBT: maze +8.5% / random -26.5%±77 / room -10.5% → maze만 | random/room은 가이던스 재생성(D4) 후 재도전 |
| 2026-07-11 | track/execution @ exec-v4 | R맵 게이팅 (Tarjan 브리지, 셀별 우회가능성) | fulfill 3구성 ×2 + ab2 9종 ×3 | 창고=hardcoded-off와 동등(-0.3/+4.7/-1.3%), 개방맵=always와 동등(전부 노이즈 내), 오류 0 | R-gated≈max(always,never) — 하드코딩 제거, 논문 3.2절 ablation 원형 |
| 2026-07-11 | sched 진단 | -t250 압박: v3 붕괴 재현 실패 (fulfill +11.4%, iron +162%) · v4(무도둑)는 전면 -4.7~-9.5% → 리버트 | squeeze 2종 + 회귀 4종 ×2 | 타임아웃-스틸 이론 반증. 서버 붕괴 원인 미상 — 8000에이전트/15k풀/iron1500t 진단 실행 중 | 브랜치 HEAD=v3 코드로 복원 |
| 2026-07-11 | sched 감사+진단 | 규모 진단: pool15k +8%, 8000ag +40.1%, iron1500t +43.3% (400t +162% → 감소 추세) | ×2 | H1 확정적: 재배정 churn → guide-path 기아 (플래너 업데이트 용량 포화, 뒷번호 에이전트 영구 기아) | v5 = churn 예산(상위 B 스왑만, 풀 분리) 구현 |
| 2026-07-11 | sched v5→하이브리드 | 붕괴 로컬 재현: ful-8000@6000t v3=순정-37% → v5=+3.9%(v3 대비 +64.6%), iron3000t 순정+102.8% / 소형맵 v5 -3~-13% → 레짐 하이브리드(대규모=예산, 소형=v3) | long 2종 ×1 + reg 4종 ×2 | H1(churn→guide-path 기아) 인과 입증 — 논문 핵심 분석 | 양 레짐 최종 검증 중 |
| 2026-07-11 | exec R맵 결함 발견 | 사이클 기준은 공허 (전 맵 95~100% 순환 위) → exec-v4 ≡ always-freeze, 서버 fulfill 회귀 재현 예상 | 맵 분석 | **국소 우회가능성(K=6 볼 재연결)**: maze 92.8/random 98.8/room 98.5% vs 창고 23.6% — 서버 분할과 정확히 일치 | exec-v5 구현, 5시드 검증 중. 논문: 정의 자체가 기여 (우회비용 한계) |
| 2026-07-12? | exec-v4 서버 (ID 6a523e43) | R게이트 v1 (사이클 기준) | 서버 11종 | 총 3.398 (v2 3.589 대비 -0.19): fulfill-C 회귀 예측 적중(0.237), maze-A -34%·room-A -42% 붕괴 / bos·rand-A +12% | 저-R 포켓=태스크 지점 → 최고가치 절단만 스킵. 교훈: 게이팅은 목적지 인식 필요 |
| 2026-07-11 | exec ablation (5시드, 클린) | never/always/R게이트 비교 | 4인스턴스×5시드 | rand: rgate +13.3% vs never · room +6.4% · fulfill 패리티 · maze 노이즈 큼 | rgate2(v5) 오염 재실행 중 — fulfill +10% 신호 검증 |
| 2026-07-11 | orz 가설 2종 기각 | detour β∈{0,1,3,8} 스윕 + budget vs legacy @3000t | orz ×2 | 전부 노이즈 범위 (β: 222~232 / legacy 1084 ≈ budget 1074, stock 901 대비 +20%) | 리더 3.3배는 미해명 — 서버 지평(30-60k틱) 또는 구조적 기법. 다음: maze-A executor 격차 |
