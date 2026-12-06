# Static Depth Diagnostic
V8의 zero-step Tensor→USD Session Layer 및 RGB 검증을 유지한다. Isaac Sim 5.1의 distance_to_image_plane을 동일 render product에 연결하고, 깨끗한 프레임과 반복 depth 및 기존 marker ON/OFF의 중앙 depth를 기록한다. 기존 RGB 기준은 변경하지 않는다.

실행: sim-to-sim 루트에서 `bash sim_to_sim_static_depth/run.sh`.
기존 V8과 동일한 환경, 모델, 참조 아카이브, 렌더러, Conda 환경이 필요하다. 설치나 원본 모델 변경 없음. 결과: `reports/alignment/static_depth_<timestamp>_<pid>.tar.gz`.

- `fresh_capture.json`: depth 파일 및 해시, 반복 측정
- `capture_diagnostics.json`: marker RGB 및 depth 진단 (depth는 진단용; 기존 RGB acceptance는 유지)
- `depth_summary.json`: 16픽셀 간격 고정 격자 3600개/뷰의 유효성, 오차, geom별 통계
- `*_depth.npz`: Isaac 실제 렌더 depth 및 반복 측정
- `*_depth_rays.npz`: MuJoCo visual group 0~2 기하 ray 결과

주의: MuJoCo ray는 Filament 실제 depth buffer가 아니다. 투명도, 메시 ray 구현, clipping, 픽셀 중심 규약, 왜곡 및 가림 차이의 영향이 있을 수 있다. 비교값은 진단용이며 G07 PASS를 선언하지 않는다. 신규 depth 임계값은 설정하지 않았다. Marker depth의 5mm 변화 검출은 진단용으로만 추가했다. 물리 적분 0 tick 조건은 유지한다. 실제 Isaac/MuJoCo 환경 실행은 미검증.

## V2: Cube USD bridge
기존 9개 자세 및 18뷰, 16px 고정 샘플 격자를 유지한다. wrapper의 큐브 위치 변경 이후 실제 USD rigid body 경로를 찾아 원래 scale/stretch를 유지하며 요청 pose를 session layer에 반영한다. 원본 USD 수정 없음. object_bridge.json에 적용 전/후 및 렌더 후 행렬 오차를 기록한다. 기존 RGB 기준 유지, 신규 depth 승인 기준 없음. 이름/rigid body API 불일치 시 중단한다. 렌더러가 USD 상태를 실제 반영했는지는 Depth 재비교로 확인해야 한다. 실행: bash sim_to_sim_static_depth_v2/run.sh. 결과: reports/alignment/static_depth_v2_<timestamp>_<pid>.tar.gz. 실제 엔진 실행 미검증.
