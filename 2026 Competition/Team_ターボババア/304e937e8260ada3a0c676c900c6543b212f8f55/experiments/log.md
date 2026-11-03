# LoRR 2026 실험 로그

| 날짜 | 브랜치/태그 | 변경 | 인스턴스 | 결과(tasks, excess_wait) | 비고 |
|---|---|---|---|---|---|
| 2026-07-10 | track/execution @ M0 | 기본 executor 참가자 파일 이식 (파리티) | maze/random/room/fulfill ×3 | maze 137→132±6, rand 697→694±8, room 153→154 (노이즈 내) | 파리티 통과 |
| 2026-07-10 | track/scheduler @ M1 | tail캐시+16×16버킷+전역최소쌍힙, 예산 min(t/2,250ms) | random-400/600t ×1 | 437 vs 419 (+4.3%), serr=0 | 스트레스 매트릭스 예정 |
| 2026-07-10 | track/execution @ M1 | delay-aware tick시뮬 절단+rhat+기구학적 predicted | 스트레스 11종 ×3 | (실행 중) | M0 대비 A/B |
| 2026-07-10 | track/scheduler @ sched-v1 | M1 힙+M2 ALT+창고 디스패치 | 전 7도메인 ×3 | iron +148.6%, orz +33.5%, bos +15.7%, rand/room/maze +10%, fulfill 패리티 | 제출 후보. 혼잡항 γ=0 휴면, 창고는 M4 재배정으로 재도전 |
| 2026-07-10 | track/scheduler @ M4 (sched-v2) | 미개봉 재배정+히스테리시스+레이스 가드(스왑호라이즌, 변경분만 쓰기) | 전 7도메인 ×3 | maze +16.6%, room +17.1%, iron +5.4%, bos +4.5%, rand +3.7%, orz +3.1%, serr=0 | 제출 후보 갱신. 창고는 디스패치 유지(힙+M4 1878 < 기본 1899) |
| 2026-07-11 | track/scheduler @ sched-v3 | 창고 디스패치 기본 해제 (장기지평 역전) | fulfill 5000틱 ×2 | 힙+M4 8917 vs 기본 8478 (+5.2%) — 1500틱 판단이 램프업 왜곡이었음 | 서버는 3k-60k틱 → 힙+M4 기본화 |
| 2026-07-11 | sched 진단 | -t250 압박: v3 붕괴 재현 실패 (fulfill +11.4%, iron +162%) · v4(무도둑)는 전면 -4.7~-9.5% → 리버트 | squeeze 2종 + 회귀 4종 ×2 | 타임아웃-스틸 이론 반증. 서버 붕괴 원인 미상 — 8000에이전트/15k풀/iron1500t 진단 실행 중 | 브랜치 HEAD=v3 코드로 복원 |
| 2026-07-11 | sched 감사+진단 | 규모 진단: pool15k +8%, 8000ag +40.1%, iron1500t +43.3% (400t +162% → 감소 추세) | ×2 | H1 확정적: 재배정 churn → guide-path 기아 (플래너 업데이트 용량 포화, 뒷번호 에이전트 영구 기아) | v5 = churn 예산(상위 B 스왑만, 풀 분리) 구현 |
| 2026-07-11 | sched v5→하이브리드 | 붕괴 로컬 재현: ful-8000@6000t v3=순정-37% → v5=+3.9%(v3 대비 +64.6%), iron3000t 순정+102.8% / 소형맵 v5 -3~-13% → 레짐 하이브리드(대규모=예산, 소형=v3) | long 2종 ×1 + reg 4종 ×2 | H1(churn→guide-path 기아) 인과 입증 — 논문 핵심 분석 | 양 레짐 최종 검증 중 |
| 2026-07-11 | orz 가설 2종 기각 | detour β∈{0,1,3,8} 스윕 + budget vs legacy @3000t | orz ×2 | 전부 노이즈 범위 (β: 222~232 / legacy 1084 ≈ budget 1074, stock 901 대비 +20%) | 리더 3.3배는 미해명 — 서버 지평(30-60k틱) 또는 구조적 기법. 다음: maze-A executor 격차 |
| 2026-07-12 | sched-v5 서버 (ID 6a52930d) | 하이브리드 검증 | 서버 11종 | 총 4.325 (+0.55): churn 수정 성공 — ful-B +260%, iron 기본선 초과, 소형맵 유지 | fulfill 잔여 -13~19% → v6 창고 기본 디스패치 (전망 4.58) |
| 2026-07-12 | orz 6000t 역전 프로브 | stock vs sched-v6 | orz ×2 | v6 +18.7% (1552 vs 1308) — 역전 없음 | 로컬-서버 orz 격차는 지평이 아니라 히든 설정 차이로 추정. 프로브 종결 |
| 2026-07-12 | 스케줄러 ablation (1차) | stock/legacy/budget ×3시드 | maze/random | legacy가 stock +15~38% (6/6) | 논문 4절 증거 완성: maze 915/855/697, room 174/160/145, rand 119/123/101 (legacy/budget/stock) — 소형맵 legacy 우위 +7~9%, 하이브리드 분기 재확인 |
| 2026-07-12 | 창고 T1 반증 (돌파구 캠페인 W0.1) | heap(v5식 매칭) vs stock 디스패치, 서버 거짓말 원인 규명 | fulfill cnt10 s0/s1 ×2 @5000t | **디스패치 +8.0% (2070 vs 1917.5), idle 0.23 vs 0.255** — cnt10(고카운터)에서 heap 열세 재현 | **T1 확정: 로컬 5k@cnt3 판단은 파라미터 레짐 불일치**. 창고 게이트 매트릭스에 cnt6/cnt10 필수. stressPG(p=0.02, dur 50-200)는 stock executor 전면 그리드락(양팔 0) — sched 신호 무효, exec 쇼케이스 후보로 이관 |
| 2026-07-12 | 리더 코드 채굴 (verstand/wonder/hcp 2024) | 채택 델타 도출 | — | 접근다리 5~8× 가중(wonder·verstand), 자기교정 γ(hcp·verstand), TSDTATD 밀도혼잡(+17.9% WH), CIATAG(+45% GAME), 에이징, hcp 창고 1위 레시피=Manhattan tail+BFS웨이브프론트+경로히트맵+무재배정 | S6~S9 노브로 구현 완료 (SCHED_APPROACH_W/CONG_FORM/GAMMA_AUTO/AGE_W, 기본 OFF). Hungarian은 대형맵 전패 — 소형맵 JV만 추진 |
| 2026-07-12 | Wave 0 야간 배치 완결 (돌파구 캠페인) | 무빌드 6종 실험 | 창고/orz/bos/iron/room, 3k~12k틱 | ① T1 확정: cnt10에서 디스패치가 힙 +8.0% ② orz 12k: v6 +23.8% vs stock (6k +18.7%보다 비율 증가 → 기아 없음, 격차는 수준 문제) ③ orz 12k: legacy 2218 ≈ budget 2158 → legacy 유지 ④ **bos 최초 측정: v6 +17.3% (2573 vs 2193) — comb-v8 서버 bos +17.3%와 정확 일치 (프록시 신뢰도 최상)** ⑤ iron: v6 3k +96% / 5k +35% (지평↑ 비율↓ = 램프업 왜곡 재확인) ⑥ room γ스윕 무효(전부 노이즈) ⑦ **orz γ스윕: γ=2 +16.8% (1813±7 vs 1552), γ=1 무효, γ=4 1737±150 — 문턱 반응, γ=2 스윗스팟** | orz γ=2는 기존 v6 노브로 즉시 sched-v7 후보. room 혼잡항은 dens-count 무효 → JV/CIATAG로. 창고 게이트 매트릭스는 cnt10 필수 |
| 2026-07-12 | ALT 정확도 감사 (S1b, orz) | BFS 진리값 vs ALT 20k쌍 | orz 1샷 | **평균 상대오차 0.16%, p95 0.78%, 근접쌍 미스랭킹 0.13%** — ALT는 orz에서 사실상 정확 | **H1-거리 가설 반증**: orz 격차는 거리 품질이 아님. S1 가치는 풀스캔(후보 커버 3.5%→100%)으로 좁혀짐. 격차 후보: 혼잡(γ2/CIATAG/승인제어), 접근가중, 태스크 선지식(S6) |
