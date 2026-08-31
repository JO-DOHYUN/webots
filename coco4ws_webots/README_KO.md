# COCO 3.0-inspired 4WS Webots demo

목적은 하나입니다: **앞/뒤를 동일 크기·반대 위상으로 조향했을 때, 공통 ICR을 기준으로 차량 기하중심이 최소반경 원을 얼마나 잘 닫는지** 저속 물리 시뮬레이션으로 확인합니다.

## 사용한 예시값

COCO 3.0 공개 자료를 기준으로 다음 값은 실제 공개 제원에 맞춰 스케일을 잡았습니다.

- 전장 1.700 m
- 전폭 0.905 m
- 전고 1.064 m
- 중량 420 kg
- 최고속도 8 km/h
- 타이어 14 inch 표기

다음 값은 공개 제원에서 확인하지 못했으므로 **시뮬레이션 예시용 추정치**입니다. 실제 차량/프로젝트 수치로 반드시 교체하세요.

- 휠베이스: 1.100 m
- 전/후 윤거: 0.740 m
- 타이어 폭: 0.090 m
- 등가 전륜 조향각: +30 deg / 후륜: -30 deg
- 시험속도: 2.0 km/h

이 예시에서 이론적인 차량 기하중심 최소반경은 `L / (2*tan(delta))`로 약 0.953 m입니다. 좌/우 타이어는 Ackermann 관계로 서로 다른 실제 조향각을 자동 계산합니다.

## 값 수정 위치 — 여기 하나만 수정

`controllers/coco4ws/user_config.py`

파일 상단에 사람이 읽기 쉬운 단위로 모아 두었습니다.

```python
WHEELBASE_M = 1.100
FRONT_TRACK_M = 0.740
REAR_TRACK_M = 0.740
TIRE_DIAMETER_M = 0.3556
TIRE_WIDTH_M = 0.090
EQUIVALENT_STEER_DEG = 30.0
TEST_SPEED_KMH = 2.0
TURN_DIRECTION = "LEFT"
```

컨트롤러가 시작할 때 휠베이스, 윤거, 타이어 크기를 실제 Webots 물리 모델에 반영합니다. 정상적인 치수/조향 변경 때문에 `.wbt`를 직접 고칠 필요가 없습니다.

## 시뮬레이션이 자동으로 하는 일

1. 앞/뒤 4개 휠을 하나의 ICR에 맞춰 조향합니다.
2. 약 1.5초간 조향이 자리잡기를 기다립니다.
3. 전진으로 360도 한 바퀴를 돕니다.
4. 출발점 대비 위치 오차(mm)와 yaw 오차(deg)를 표시합니다.
5. 기본 설정에서는 같은 조향을 유지하고 후진으로 다시 360도 한 바퀴를 돕니다.
6. 화면 왼쪽 위에 이론 최소반경과 FL/FR/RL/RR 실제 조향각을 계속 표시합니다.

## webots.cloud에서 실행

1. 이 ZIP을 압축 해제합니다.
2. GitHub에서 새 **public repository**를 하나 만듭니다.
3. 압축 해제한 내용(`webots.yaml`, `worlds`, `controllers`)을 repository 루트에 그대로 업로드합니다.
4. GitHub에서 `worlds/coco_4ws.wbt`를 연 뒤 그 페이지 주소를 복사합니다. 주소에는 `blob/main/worlds/coco_4ws.wbt`가 포함되어야 합니다.
5. webots.cloud의 **Simulation/Demo 추가 화면**에 그 GitHub world URL을 넣습니다.
6. 실행 후 Play를 누릅니다. `webots.yaml`에 `dockerCompose: theia`를 넣어 두었기 때문에 지원되는 경우 온라인 IDE에서 `user_config.py`도 수정할 수 있습니다.

> `Add an animation` 화면에는 이 파일을 넣는 것이 아닙니다. 이 프로젝트는 **Demo/Simulation**용입니다.

## 모델 범위

- 실제 COCO 3.0 CAD 복제물이 아닙니다. 외형은 공개된 제품 형태와 공개 전체 치수에 맞춘 간결한 시각 프록시입니다.
- 실제 COCO 3.0의 휠베이스/윤거/조향 최대각은 공개 확인이 되지 않아 추정치입니다.
- 랙, 타이로드, 너클의 실제 링크 치수는 아직 넣지 않았습니다. 현재 모델은 각 휠 조향축을 직접 제어하는 방식이며, **4WS 기하 + 타이어/차체 물리 검증**에 집중합니다.
- 빈 평면 저속 시험이므로 현 단계에서 불필요한 서스펜션, 냉장장치, 배터리 전기모델 등은 넣지 않았습니다.

## 참고한 공개 자료

- HYMOBILITY COCO 3.0 공식 페이지: https://www.hymobility.net/ko/coco30
- COCO 3.0 제원 소개(전장/전폭/전고, 8 km/h, 14 inch): https://storyhealing.tistory.com/v/1063
- hy COCO 3.0 중량 420 kg / 냉장용량 260 L 보도: https://www.chosun.com/special/special_section/2022/12/16/QRNHZ3LDYZDH3AZDHDIPP77AYM/
- Webots cloud demo 구조: https://github.com/cyberbotics/webots-cloud
