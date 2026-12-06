# A0509 Pre-Physics 통합 재검증

Isaac Sim 원본은 기준으로 유지하고, 기존 선정된 MuJoCo Tint XML만 검사한다. 광원 배율 보정, RGB fitting, 물리 및 제어기 튜닝을 수행하지 않는다.

## 실행

```bash
cd ~/a0509_vla_linux_field_bundle_20260903/lhj/sim-to-sim
unzip ~/Downloads/sim_to_sim_prephysics.zip
bash sim_to_sim_prephysics/run.sh
```

기존 configs/env.sh, Isaac Sim 5.1, MuJoCo 3.15 risk_cf 환경, Filament 기존 빌드와 이전 실행 모델이 필요하다. 다른 빌드/렌더러 수정 작업과 동시에 실행하지 않는다. 기존 C++ 소스 및 바이너리를 백업하고 종료 시 복원한다. 강제 SIGKILL 또는 전원 차단 시 복원이 보장되지 않는다.

## 검증 항목

| Gate | 검사 | 한계 |
|---|---|---|
| G01 | 기준 해시, Tint 재생성, 최종 원본 보존 | 설치 환경의 모든 역사적 의존성 해시는 알려져 있지 않음 |
| G02 | 링크/관절/축/원점/제한 비교 | 런타임 추출 결과 필요 |
| G03 | 원본 메시 정점/삼각형 및 MuJoCo 형상 비교 | PhysX cooked hull 및 실제 접촉 표면 동등성은 별도 검증 |
| G04 | 질량/CoM/관성/중력/물리 설정 | 동적 질량행렬 검증은 물리 단계 |
| G05 | 작업대/큐브/바닥/텍스처 | 원본 의존성 및 모델 검사 |
| G06 | red/yellow/blue 작업 자세의 FK | 실제 수집 및 안정성 필요 |
| G07 | 두 카메라 내외부/투영 | 렌더러 수준의 왜곡·클리핑 전체 검증은 미완료 |
| G08 | Tint RGB/HDR 다중 자세, 큐브 색상과 작업대 ROI | ROI는 segmentation이 아니며 광량 절대 단위 및 동적 HDR 동기화 미검증 |
| G09 | 60Hz 업데이트, 10Hz 프레임, marker 기반 상태 대응 | 정확한 GPU 노출 시점 및 개별 physics tick 실시간성 미검증 |
| G10 | Tint 600 Hold + 600 Moving 프레임, 7200 physics steps, 독립 RGB 재현성 | 로봇 자세 유지 성능은 렌더링 deadline과 별도 판정 |
| G11 | VLA 진입점 후보와 전처리 코드 인벤토리 | 실제 실행 경로/processor tensor/weights 동일성 미검증, BLOCKED |
| G12 | 전수 gate 종합 | PARTIAL/BLOCKED를 PASS로 승격하지 않음 |

작업 자세는 원본 제어 앱의 red/yellow/blue 타깃 접근, 파지, 이송 관련 진단이다. 원본 IK 실패와 자세 불안정도 보존한다. 기존 RGB 경로에는 HDR Annotator를 붙이지 않는다. 별도 left HDR 경로를 사용하고 left/right RGB를 수집한다. 기존 원본 RGB-only 독립 비교는 red에서 수행한다.

## 판정과 결과

CONFIG_PASS, MEASUREMENT_PASS, PARTIAL, FAIL, BLOCKED를 분리한다. 수치 허용오차는 연구 최종 승인 기준이 아닌 잠정 진단 기준이다. `prephysics_summary.json`에 명시된다. 전체 승인에는 모든 Gate가 통과해야 한다. G03/G07/G08/G09/G11에는 알려진 범위 제한이 있으므로 이번 실행만으로 전체 승인이 보장되지 않는다. 종료 코드 2는 진단 결과 미승인일 수 있으므로 로그를 확인한다.

`reports/alignment/prephysics_*.tar.gz` 및 `.sha256` 생성. `prephysics_summary.json`, `prephysics_summary.md`, `phase_status.tsv`, `integrity.log`, `candidate_manifest.json`, `static_checks.json`, `paired_rgb.json`, `paired_hdr.json`, `live/summary.json`, 동기화 결과, VLA inventory와 원본 로그 포함(실행한 단계에 한함). 실패한 경우에도 결과를 보존한다. 압축 생성 후 gzip/tar 검사를 수행한다.

## 로컬 검증 범위

기존 환경 후보 XML로 Tint를 재생성한 해시가 기존 선정 XML과 일치함을 확인했다. 47개 색상 변경, SHA256 `2aa6f4798cb28e46c8da37a8ac8385d737134ae582bcbb43a8918117a7ec426b`. 원격 Isaac/GPU/C++ 실행은 아직 검증하지 않았다.
