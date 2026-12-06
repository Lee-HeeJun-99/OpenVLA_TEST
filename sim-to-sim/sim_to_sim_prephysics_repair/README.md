# Pre-Physics Repair — G08/G09/G10 diagnostic package

## 실행
기존 Ubuntu 작업 디렉터리에서 실행합니다. 추가 설치 없이 기존 risk_cf, Isaac Sim 5.1 및 Filament 증분 빌드 환경을 재사용합니다.

```bash
cd ~/a0509_vla_linux_field_bundle_20260903/lhj/sim-to-sim
unzip ~/Downloads/sim_to_sim_prephysics_repair.zip
bash sim_to_sim_prephysics_repair/run.sh
```

기본적으로 `reports/alignment/prephysics_20261206_125819_121626.tar.gz`를 읽습니다. 파일 위치가 다르면 `bash sim_to_sim_prephysics_repair/run.sh /path/to/prephysics_20261206_125819_121626.tar.gz`로 지정하십시오. SHA256 `4bb77e80ed3c97cf25ee270d393f9f94d8ee70dac321081daf4f11965ef076bb`가 일치하지 않으면 실행을 중단합니다. 과거 결과 파일은 수정하지 않습니다. 이전 의존성 해시를 검사하며 Tint XML은 기존 선정 모델과 정확히 동일해야 합니다.

## G08: optical ablation
안정성 Gate를 통과한 과거 8개 작업 자세 x 좌/우 카메라 x 6개 후보 = 96개 RGB를 원본 RGB 렌더러로 비교합니다. Tint, Table Raw, Floor Raw, Cube Raw, Robot Raw, Tint ACES의 개별 변경 효과를 확인합니다. 작업대/바닥은 텍스처 파일 자체가 아닌 색상 계수만 변경합니다. 작업대 다리 색상은 별도 ablation하지 않습니다. 조명 강도 1985/555는 변경하지 않습니다. 새로운 물리 연산이나 이미지 밝기 보정을 하지 않습니다. 원본 Isaac RGB와 과거 MuJoCo PNG 해시 및 Tint 픽셀 일치를 검사합니다. ROI는 near/far 및 화면 경계 clipping을 적용한 기하학적 사각형 투영이며 완전한 객체 분할이 아닙니다. 가려진 로봇 영역이 포함될 수 있습니다. 새 후보의 HDR 및 별도 독립 자세는 이 패키지에서 검증하지 않습니다. 후보 자동 승인/적용 없음.

## G09: marker sync
Isaac 원본 카메라 RGB만 사용. 60Hz physics tick마다 현재 카메라에 상대적인 안전 화면 좌표에서 독립적으로 코드화된 marker 위치를 생성합니다. 색상/연결 영역 크기/형상으로 blind detection을 수행합니다. 예상 위치로 검출 후보를 고르지 않습니다. 100프레임 전체 검출, 5px 이내, RMSE 3px 이하, 100ms 간격, 0 tick 최적 lag 기준을 유지합니다. 화면 밖, 복수 후보, 오검출은 실패로 기록합니다. 실제 노출 시각 검증은 아닙니다. 최신 MuJoCo marker 검사 이전 결과는 유지하며 이번에는 Isaac 실패만 재검증합니다.

## G10: profile replay
과거 `live/hold.json`, `live/moving.json`의 각 600개 state를 재사용합니다. Hold A, Fixed 112, Moving A, Hold B를 각각 독립 프로세스에서 10Hz로 총 2,400프레임 실행합니다. 지연 발생 상태를 고정하여 상태 의존성을 확인합니다. 렌더 장면 업데이트, `mjrf_render`, `mjrf_waitForFrame`, 텍스트 그리기 시간을 분리합니다. 이 함수 시간은 GPU 실행 시간 자체와 동일하지 않습니다. 내부 실행 시간과 end-to-end service, 누적 dispatch/deadline 지연을 함께 기록합니다. 과거 RGB 해시 일치를 요구합니다. 지연이 재현되지 않아도 원인이 해결됐다고 판단하지 않습니다. GPU telemetry 및 vmstat는 사용 가능할 때만 수집합니다. 진단 instrumentation 및 telemetry 자체가 성능에 영향을 줄 수 있습니다. 실제 live physics 시험은 이후 별도로 재수행해야 합니다.

## 무결성 및 결과
기존 빌드 디렉터리를 잠그고, 진단 컴파일 전에 원본 C++ 소스 및 실행 파일/라이브러리를 백업합니다. 종료/일반 인터럽트 시 복원 및 SHA256 검사를 수행합니다. 전원 차단 또는 SIGKILL은 자동 복원 불가할 수 있으므로 실행 중 다른 빌드 작업을 피하십시오. GPU/컴파일 오류가 발생해도 가능한 결과를 압축합니다.

결과 `reports/alignment/prephysics_repair_*.tar.gz`와 `.sha256`가 생성됩니다. 실제 압축 파일을 보내주십시오. `repair_summary.json`, `phase_status.tsv`, `optical/summary.json`, `sync_isaac/summary.json`, `profile/summary.json`, 프레임별 JSONL, `gpu_telemetry.csv`, `integrity.log` 포함. 이전 압축 파일 추출본은 임시 디렉터리에 두고 종료 시 제거합니다. 정상 종료도 물리 정합 승인으로 해석하지 않습니다.

## 범위 제한
G03 cooked hull, G06 불안정 Close/누락 Lift, G07 렌즈 및 정확한 clipping, G11 실제 VLA processor와 모델 가중치 동일성은 여전히 미완료입니다. Isaac 원본, Tint 원본 및 물리/제어기 파라미터 변경 없음. 최종 승인 보류.
