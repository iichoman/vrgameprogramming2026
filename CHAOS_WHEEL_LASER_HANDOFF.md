# Chaos 휠 레이저 검사 연결 메모

대상: `factory_p1`의 Chaos 통합 실행, `wheel_fl` 한 작업. 구현 위치는 `FactoryChaosSimulation.cpp/.h`, 3D 표시는 `FactoryChaosLaserVisual.cpp`, 근접창은 `FactoryWheelCloseup.cpp`다.

## 공정과 판정

| 단계 | 실행 시점 | 다음 동작 허용 조건 |
|---|---|---|
| 도착 허브 | 차체 도킹 후, 앞왼 휠 공급 접근 전 | 5광선 중 3개 이상 명중, 중심 잔차 1 mm 이하 |
| 삽입 직전 허브 | 정렬 후 직선 삽입 전 | 위 조건 및 도착 허브 중심 대비 변화 5 mm 이하 |
| 장착 후 휠 | 체결 연결과 그리퍼 해제 후 | 위 조건 및 삽입 직전 허브 중심 대비 차이 5 mm 이하 |

각 광선은 0.25초 간격이다. 현재 검사 대상은 **Chaos 물리 바디 자세에 따라 움직이는 반지름 8 cm 가상 구형 프록시**다. 실제 CAD 허브 표면·휠 볼트·축 방향을 영상으로 복원한 검사가 아니다. 프록시와 5광선의 결과만 공정 진행에 쓰며, 붉은 33 cm 3D 레이저 면과 하얀 접촉선은 화면용 스캔 범위 표현이다. 표시 메시를 물리 바디 위치에 맞추거나 레이저 결과를 성공값으로 덮어쓰지 않는다.

기존 Chaos 자세 provider가 차체나 부품을 보고하지 않으면 측정 시각을 갱신하지 않는다. 오래된 자세를 이용해 레이저 검사나 삽입을 통과시키지 않는다. 검사 실패는 `Fault`로 작업을 멈춘다.

## UI 데이터

근접창 상태 텍스트는 세 단계의 `대기/측정 중/통과/실패`, 명중 수, 잔차, 측정 시각을 보여준다. 기존 센서 탭에는 아래 채널을 게시한다. 접두사는 `chaos.wheel_fl.laser.`이다.

- `dock.hits`, `dock.residual_mm`
- `premount.hits`, `premount.residual_mm`
- `final.hits`, `final.residual_mm`

완료한 검사는 역사적 검사 기록으로 유지한다. 화면용 면의 41개 꼭짓점은 측정 광선 5개나 신뢰도의 근거가 아니다. 팀원 UI에서 이를 실제 허브 형상 측정치라고 표시하면 안 된다.

## 검증 상태

- `BuildEditor.ps1`: 성공.
- `RunFactoryChaosTest.ps1 -Mode Physics`: 24/24 통과. 장착 후 프록시 5광선 기하 계산은 격리 검사로 확인.
- `RunFactoryChaosTest.ps1 -Mode Cycle`: 기존 `wheel_fr` 삽입 경로 이탈로 전체 사이클 실패. 그 전 `wheel_fl` 도착 검사 5/5, 잔차 0.06 mm, 40.90 s; 삽입 직전 검사 5/5, 잔차 0.22 mm, 49.48 s를 보고서에서 확인. 장착 후 단계는 이 실행에서 도달하지 못함.
- 보고서: `Saved/FactoryChaosReport.json`, `Saved/FactoryChaosCycleReport.json`의 `wheel_fl_laser` 배열. 렌더링 없는 검사는 실제 화면의 색·가시성·구도를 보증하지 않는다.

실행 화면 확인은 `factory_p1`을 Play하고 `휠 근접 보기`를 열어 앞왼 휠 공정에서 수행한다. 메인 화면과 근접창은 동일한 3D 컴포넌트를 렌더링한다. Chaos 모드의 영상 인식 카메라 provider는 아직 연결되지 않았으며, 근접 영상 자체를 검사 합격 근거로 사용하지 않는다.
