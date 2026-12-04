# PARS

**Procedural Active Ragdoll System**

애니메이션과 물리 시뮬레이션을 결합해 캐릭터의 움직임과 충돌 반응을 구현하는 프로젝트입니다.
캐릭터의 강체와 관절이 목표 애니메이션 자세를 추종하면서 외력과 주변 환경에 반응하도록 구성합니다.

Microsoft MiniEngine을 확장한 **C++ · DirectX 12 · PhysX 5.6.1 · Dear ImGui** 기반의 Windows x64 프로젝트입니다.

[레퍼런스 영상](#레퍼런스-영상) · [발표자료](#발표자료) · [구현 동영상](#구현-동영상) · [구현한 기능](#구현한-기능) · [구현 방법](#구현-방법) · [빠른 시작](#빠른-시작) · [개발 가이드](docs/DEVELOPMENT.md) · [참고 문헌](#참고-문헌)

## 레퍼런스 영상

캐릭터의 피격 반응, 이동 중 충돌, 균형을 잃고 넘어지는 동작을 참고하는 외부 영상입니다.
아래 GIF는 짧은 미리보기이며, 이미지나 **영상 보기**를 누르면 원본 MP4 파일을 열 수 있습니다.

| RDR2 · 피격 반응 | RDR2 · 이동 중 충돌 | 유포리아 레퍼런스 · 충격 반응 |
| --- | --- | --- |
| [![RDR2 피격 반응 미리보기](docs/media/reference-rdr2-hit.gif)](docs/media/RDR2레퍼런스동영상.mp4) | [![RDR2 이동 중 충돌 미리보기](docs/media/reference-rdr2-collision.gif)](docs/media/RDR2레퍼런스동영상2.mp4) | [![유포리아 레퍼런스 충격 반응 미리보기](docs/media/reference-euphoria.gif)](docs/media/유포리아레퍼런스동영상%20.mp4) |
| [영상 보기](docs/media/RDR2레퍼런스동영상.mp4) · 약 11초 | [영상 보기](docs/media/RDR2레퍼런스동영상2.mp4) · 5초 | [영상 보기](docs/media/유포리아레퍼런스동영상%20.mp4) · 약 6초 |

## 발표자료

프로젝트의 목표, 기술적 접근과 주차별 진행 내용을 정리한 발표자료입니다.

| 1주차 | 2주차 | 3주차 | 4주차 | 5주차 | 6주차 | 🏁 최종 발표 |
| --- | --- | --- | --- | --- | --- | :---: |
| [1주차 발표자료](https://www.canva.com/design/DAHYFBn98Zc/BCHxzDVSFVDVx0fE3fzTkA/edit) | [2주차 발표자료](https://canva.link/yow5q7gh7rrlmi0) | [3주차 발표자료](https://canva.link/fzt4crcfri8y5z5) | [4주차 발표자료](https://canva.link/18hwphk0quld8vq) | [5주차 발표자료](https://canva.link/dzdkvjx6ccbscot) | [6주차 발표자료](https://canva.link/pbej0sv3bg1hyfz) | **[최종 발표자료](https://canva.link/26qup4t0l1h1wf5)** |

## 구현 동영상

PARS 실행 장면입니다. 미리보기를 누르면 해당 장면의 전체 영상을 열 수 있습니다.

| 평지에서 밀침 · 발 디디기 | 평지에서 밀침 · 넘어짐 |
| --- | --- |
| [![어깨가 부딪힌 뒤 옆으로 발을 디디는 슬로 모션](docs/media/implementation/flat-shove-step.gif)](docs/media/implementation/flat-shove-step.mp4) | [![달려오는 캐릭터에 밀려 바닥에 넘어지는 장면](docs/media/implementation/flat-shove-fall.gif)](docs/media/implementation/flat-shove-fall.mp4) |
| 어깨가 부딪히자 옆으로 발을 옮겨 기울어진 몸을 받칩니다. | 달려오는 캐릭터에 밀려 비틀거리다 바닥에 쓰러집니다. |

| 화살 피격 · 앞으로 쓰러짐 | 화살 피격 · 뒤로 넘어짐 |
| --- | --- |
| [![피격 후 무릎이 접히며 앞으로 쓰러지는 장면](docs/media/implementation/arrow-fall-forward.gif)](docs/media/implementation/arrow-fall-forward.mp4) | [![피격 후 상체가 뒤로 젖혀지는 장면](docs/media/implementation/arrow-fall-backward.gif)](docs/media/implementation/arrow-fall-backward.mp4) |
| 화살을 맞고 두 팔을 몸 앞으로 모은 뒤, 무릎이 접히며 앞으로 쓰러집니다. | 화살을 맞자 상체가 뒤로 젖혀지고 몸이 옆으로 돌아 바닥에 닿습니다. |

| 좁은 다리에서 밀침 | 절벽 가장자리에서 화살 피격 |
| --- | --- |
| [![나무다리에서 밀려 아래로 떨어지는 장면](docs/media/implementation/bridge-shove-fall.gif)](docs/media/implementation/bridge-shove-fall.mp4) | [![화살을 맞고 절벽 끝에서 뒷걸음질하는 장면](docs/media/implementation/cliff-arrow-fall.gif)](docs/media/implementation/cliff-arrow-fall.mp4) |
| 좁은 나무다리에서 옆으로 밀려 아래 돌바닥으로 떨어집니다. | 화살을 맞고 뒷걸음질하다 가장자리 너머로 떨어집니다. |

<a id="주요-기능"></a>

## 구현한 기능

| 기능 | 내용 |
| --- | --- |
| 액티브 래그돌 | 애니메이션·패시브 래그돌·액티브 래그돌 모드 전환과 물리 포즈 렌더링 |
| 물리 기반 자세 추종 | 관성·고유진동수 기반 PD 구동과 중력·코리올리/원심력·목표 가속도에 대한 추가 보상 |
| 균형 회복과 절차적 발 디딤 | 질량중심의 위치와 속도로 회복 영역을 예측하고, 다리가 닿는 범위에서 일반·앞 교차·뒤 교차 딛기 선택 |
| 모션 매칭과 피격 반응 | 교차 딛기와 밀침·낙상에 맞는 애니메이션을 현재 물리 자세에서 연결하고, 화살에 맞은 부위로 손을 뻗도록 팔 자세 보정 |
| 캐릭터 조작과 충격 실험 | 걷기·달리기, 이동 애니메이션 블렌딩, 구 발사를 이용한 충격 반응 확인 |
| 물리 애셋 편집 | 강체와 관절, 트위스트·스윙 제한 및 드라이브 설정 편집·저장 |
| 동작 비교와 분석 | 키네마틱 기준 더미와 액티브 래그돌 비교, 바디·관절 오차 확인, HTML·CSV 보고서 |

## 구현 방법

### 질량중심과 지지 영역으로 균형 판단

<img src="docs/media/implementation/center-of-mass.png" width="460" alt="두 발의 지지 영역 안에 표시한 현재 질량중심의 지면 투영점과 목표점">

주황색 테두리는 두 발이 만드는 지지 영역입니다. 초록색은 현재 질량중심(COM)을 지면에 투영한 점이고, 노란색은 균형을 잡으려는 목표점입니다. 두 점의 앞뒤·좌우 차이가 자세를 보정할 때 쓰는 오차입니다. [그림 출처 · Victor B. Zordan, GDC 2004](https://media.gdcvault.com/gdc04/slides/motion_capture-driven_sim.pdf#page=18)

PARS는 물리 틱마다 전신 COM의 위치와 속도를 구합니다. 발바닥을 지면에 투영해 만든 지지 영역과 예측 COM을 비교해 새 걸음이 필요한지 판단합니다. 땅에 닿은 발의 예상 지면반력은 자코비안 전치로 관절 토크에 반영합니다. [발 지지 판정](MiniEngine/Model/FootSupport.cpp) · [지지 토크 계산](MiniEngine/Model/RagdollSupport.cpp)

### 선형 역진자 모델로 다음 착지점 선택

<img src="docs/media/implementation/step-recovery-ingame.png" width="440" alt="기울어진 캐릭터의 발 옆에 연초록 회복 영역을 표시한 PARS 실행 화면">

PARS 실행 화면에서 발 옆의 연초록색은 **균형을 회복하려면 다음 발을 어디에 디뎌야 하는지** 보여주는 영역입니다. COM 위치가 같아도 몸이 더 빠르게 밀리면 회복 영역은 밀린 방향으로 더 멀어집니다.

선형 역진자 모델에서 캡처 포인트(ICP)는 지금 그곳에 압력중심을 두면 몸의 수평 속도가 점차 0에 가까워지는 지점입니다. PARS는 현재 COM의 수평 위치와 속도로 ICP를 구하고, 이동발이 착지할 때까지 이 점이 어디로 움직일지 예측합니다.

지지발 안에서 압력중심이 움직일 수 있는 범위와 착지할 발바닥의 크기를 반영해 회복 영역을 구합니다. 그 영역과 다리의 도달 영역이 겹치는 곳부터 관절 한계와 반대쪽 다리와의 충돌을 검사해 착지점을 고릅니다. [구현 상세](docs/FOOTSTEP_RECOVERY_REGIONS.md) · [모델 참고 · Griffin 외, 2023](https://arxiv.org/abs/2307.11968)

### 현재 래그돌 자세와 이어지는 모션 프레임 선택

![프레임 데이터 저장, 용도별 섹터 선택, 현재 래그돌과 후보 프레임의 오차 비교](docs/finalppt/motion-matching-implementation.ko.png)

원본 애니메이션을 초당 약 60프레임으로 샘플링해 클립 번호, 재생 시각, 자세와 움직임을 저장합니다. 같은 용도의 프레임은 배열에 연속으로 두고, 섹터마다 시작 인덱스와 프레임 수를 기록합니다.

교차 딛기에서는 보행 섹터에서 이동발과 교차 방향이 맞는 후보를 찾습니다. 진행 방향과 남은 스윙 시간을 고려한 뒤 양발의 위치·속도와 골반의 예상 이동량을 비교합니다. 상체 균형 반응에서는 현재 래그돌과 후보 프레임의 머리·양손 위치를 비교합니다. 조건을 만족하는 후보 중 오차가 가장 작은 프레임부터 해당 클립을 재생합니다. [프레임 저장과 검색 코드](MiniEngine/Model/MotionMatching.cpp)

<a id="build-and-run"></a>

## 빠른 시작

### 개발 환경

- Windows x64 및 DirectX 12를 지원하는 GPU·드라이버
- Visual Studio 2022 **17.14 이상**: **C++를 사용한 데스크톱 개발**, **MSVC v143**, **Windows SDK**
- **Windows용 C++ CMake 도구**(CMake 3.25 이상), **Git**

### 빌드 및 실행

1. 저장소를 복제하고 [`MiniEngine/ModelViewer/ModelViewer.slnx`](MiniEngine/ModelViewer/ModelViewer.slnx)를 엽니다.
2. **Debug / Windows**(x64)를 선택하고 **ModelViewer**를 시작 프로젝트로 설정합니다.
3. **F5**로 빌드하고 실행합니다. 기본 장면에서 물리 테스트와 캐릭터를 확인할 수 있습니다.

첫 빌드는 인터넷 연결이 필요하며, NuGet·vcpkg 의존성 복원과 PhysX 빌드 때문에 시간이 더 걸립니다.
`.slnx`를 열 수 없는 환경에서는 같은 폴더의 [`ModelViewer.sln`](MiniEngine/ModelViewer/ModelViewer.sln)을 사용합니다.

명령줄 빌드, 구성별 차이와 ARM64 안내는 [개발 가이드](docs/DEVELOPMENT.md#빌드)에 정리되어 있습니다.

## 기본 사용법

| 입력 | 동작 |
| --- | --- |
| **WASD** | 캐릭터 이동 |
| **Shift** | 달리기 |
| **뷰포트 좌클릭** | 커서를 숨기고 마우스 이동으로 시점 회전 |
| **마우스 오른쪽 버튼 유지** | 뷰포트 조작 중 조준 |
| **조준 중 왼쪽 클릭** 또는 **R** | 충격 실험용 구 발사 |
| **Esc** | 뷰포트 조작 중에는 커서 해제, 커서가 풀린 상태에서는 종료 |
| **Tab** | 캐릭터 조작 ↔ 자유 카메라 전환 |
| **F** | 게임 물리·애니메이션 0.1배속 ↔ 정상 속도 전환 |
| **P** | 게임 물리·애니메이션 일시정지 ↔ 재개 |
| **G** | 더미 리셋 및 발사체 제거 |
| **WASD / Q·E** | 자유 카메라에서 수평 / 아래·위 이동 |
| **F1** | 물리 테스트 패널 표시 전환 |
| **F2** | 맵 디버그 표시 전체 숨기기 / 기존 표시 복원 |

**창 → 래그돌 비교**에서 **시뮬레이션 A 시작**(대기·걷기·달리기) 또는 **시뮬레이션 B 시작**(직진·유턴)을 누르면 두 더미를 비교할 수 있습니다.
**HTML 저장**으로 결과를 내보내고, 보고서에서 CSV 다운로드와 인쇄/PDF 저장을 할 수 있습니다.
상자 낙하 실험, 물리 애셋 편집과 세부 조작법은 [개발 가이드](docs/DEVELOPMENT.md#조작과-실험)를 참고하세요.

## 프로젝트 구조

| 경로 | 역할 |
| --- | --- |
| [`MiniEngine/Core`](MiniEngine/Core) | 렌더링 기반, 입력·카메라, 물리 월드, 게임 프레임워크 |
| [`MiniEngine/Model`](MiniEngine/Model) | 모델·애니메이션, 물리 애셋, 래그돌과 캐릭터 제어 |
| [`MiniEngine/ModelViewer`](MiniEngine/ModelViewer) | 실행 프로그램, 편집 UI, 비교·검증 도구 |
| [`MiniEngine/Tests`](MiniEngine/Tests) | 물리·캐릭터·컴포넌트 관련 테스트 |
| [`ThirdParty`](ThirdParty) | PhysX와 Dear ImGui 소스 |
| [`docs`](docs) | 개발 가이드, 설계·검토 기록, 레퍼런스 영상과 구현 영상 |
| [`Tools`](Tools) · [`vcpkg`](vcpkg) | 개발 도구와 의존성 설정 |

`Samples`, `Libraries`, `TechniqueDemos`, `Assets`에는 기반 프로젝트의 예제·공용 코드·애셋을 보존합니다.

## 관련 문서

| 문서 | 내용 |
| --- | --- |
| [개발 및 실행 가이드](docs/DEVELOPMENT.md) | 빌드, 실행 옵션, 조작법, PVD 연결, 테스트 명령 |
| [PVD 설치 가이드](docs/PVD_SETUP.md) | 다른 PC에서 디버거 설치·연결 확인 |
| [COM 균형 제어](docs/COM_BALANCE_PLAN.md) | 질량중심과 지지 영역을 이용한 제어 설계 |
| [절차적 발 디딤](docs/PROCEDURAL_FOOTSTEP_PLAN.md) | 발 디딤 계획과 진행 기록 |
| [캐릭터 몸통 충돌](docs/CHARACTER_BODY_IMPACT_PLAN.md) | 캐릭터 간 충돌 처리 설계 |
| [PhysX 통합](ThirdParty/PhysX/README.PARS.md) · [ImGui 통합](ThirdParty/ImGui/README.PARS.md) | 포함 버전, 빌드와 사용 방법 |

## 참고 문헌

프로젝트의 제어식과 균형 제어 개념에 참고한 자료입니다.

1. **3중 추가 보상**

   Pradeep K. Khosla, Takeo Kanade (1988).
   [*Experimental Evaluation of Nonlinear Feedback and Feedforward Control Schemes for Manipulators*](https://publications.ri.cmu.edu/storage/publications/pub_files/pub3/khosla_pradeep_1988_1/khosla_pradeep_1988_1.pdf).
   *The International Journal of Robotics Research*, 7(1), 18–28.

   중력, 코리올리·원심력, 목표 가속도에 대한 관성 보상을 더하는 피드포워드 제어 구성의 참고 문헌입니다.

2. **관성·고유진동수 기반 PD 구동식**

   Kevin M. Lynch, Frank C. Park (2017).
   [*Modern Robotics: Mechanics, Planning, and Control*](https://modernrobotics.org/). Cambridge University Press.

   관성과 고유진동수·감쇠비의 관계를 이용한 PD 게인 산정의 참고 문헌입니다.
   관련 설명은 [11.4절 보충 강의: 토크·힘 입력을 이용한 운동 제어](https://modernrobotics.northwestern.edu/nu-gm-book-resource/11-4-motion-control-with-torque-or-force-inputs-part-1-of-3/)에서 확인할 수 있습니다.

3. **COM(질량중심) 기반 균형 제어 개념**

   Victor B. Zordan (2004).
   [*Controlling Reactive, Motion Capture-driven Simulated Characters*](https://media.gdcvault.com/gdc04/slides/motion_capture-driven_sim.pdf). GDC 2004.

   질량중심과 발이 만드는 지지 다각형을 이용한 캐릭터 균형 제어 개념의 참고 자료입니다.

4. **선형 역진자 모델을 이용한 회복 영역과 교차 딛기**

   Robert Griffin, James Foster, Stefan Fasano, Brandon Shrewsbury, Sylvain Bertrand (2023).
   [*Reachability Aware Capture Regions with Time Adjustment and Cross-Over for Step Recovery*](https://arxiv.org/abs/2307.11968).

   발이 닿을 수 있는 범위와 교차 딛기를 고려해 균형을 회복할 착지 영역을 구하는 방법을 참고했습니다.

## 라이선스 및 출처

이 프로젝트는 [MIT 라이선스](LICENSE)를 따릅니다.
기반 엔진인 MiniEngine은 Microsoft의 [DirectX-Graphics-Samples](https://github.com/microsoft/DirectX-Graphics-Samples)에서 가져왔으며, 원본 저작권과 라이선스 고지를 보존합니다.
외부 라이브러리, 샘플 애셋과 레퍼런스 영상의 권리는 각 권리자에게 있습니다. 포함된 라이브러리와 애셋은 각자의 라이선스를 따릅니다.
