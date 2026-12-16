#  발표 PPT 만들기 — Windows PowerPoint 를 COM 으로 조종 (설치된 PowerPoint 만 있으면 됨)
#    powershell -ExecutionPolicy Bypass -File make_ppt.ps1 -Src <TP_solution 폴더> -Work <작업 폴더> -Url <GitHub 주소>
#    작업 폴더에 TP_run_5x.mp4 · poster5x.png · gcs_end.png · map_end.png 가 있어야 함 (영상에서 뽑은 것)
param([string]$Src, [string]$Work, [string]$Url)
$ErrorActionPreference = 'Stop'

$W = 960; $H = 540
function RGB($r,$g,$b) { return $r + 256*$g + 65536*$b }
$NAVY = RGB 20 40 80; $BLUE = RGB 40 90 170; $GRAY = RGB 90 90 90; $GREEN = RGB 20 130 60; $LIGHT = RGB 235 241 250
$FONT = '맑은 고딕'

$pp = New-Object -ComObject PowerPoint.Application
$pres = $pp.Presentations.Add(0)
$pres.PageSetup.SlideWidth = $W; $pres.PageSetup.SlideHeight = $H

function NewSlide($title) {
  $s = $pres.Slides.Add($pres.Slides.Count + 1, 12)          # ppLayoutBlank
  $bar = $s.Shapes.AddShape(1, 0, 0, $W, 52); $bar.Fill.ForeColor.RGB = $NAVY; $bar.Line.Visible = 0
  $t = $s.Shapes.AddTextbox(1, 24, 8, $W - 120, 40)
  $t.TextFrame.TextRange.Text = $title
  $t.TextFrame.TextRange.Font.Name = $FONT; $t.TextFrame.TextRange.Font.Size = 24
  $t.TextFrame.TextRange.Font.Bold = 1; $t.TextFrame.TextRange.Font.Color.RGB = RGB 255 255 255
  $n = $s.Shapes.AddTextbox(1, $W - 70, 14, 60, 30)
  $n.TextFrame.TextRange.Text = "$($pres.Slides.Count) / 10"; $n.TextFrame.TextRange.Font.Size = 12
  $n.TextFrame.TextRange.Font.Color.RGB = RGB 200 210 230; $n.TextFrame.TextRange.ParagraphFormat.Alignment = 3
  return $s
}
function Text($s, $l, $t, $w, $h, $txt, $size = 14, $color = $GRAY, $bold = 0) {
  $b = $s.Shapes.AddTextbox(1, $l, $t, $w, $h)
  $b.TextFrame.WordWrap = -1
  $r = $b.TextFrame.TextRange; $r.Text = $txt
  $r.Font.Name = $FONT; $r.Font.Size = $size; $r.Font.Color.RGB = $color; $r.Font.Bold = $bold
  $r.ParagraphFormat.SpaceAfter = 4
  return $b
}
function Pic($s, $path, $l, $t, $w, $h) {
  $p = $s.Shapes.AddPicture($path, 0, -1, $l, $t)
  $k = [Math]::Min($w / $p.Width, $h / $p.Height)
  $p.LockAspectRatio = -1; $p.Width = $p.Width * $k
  $p.Left = $l + ($w - $p.Width) / 2; $p.Top = $t + ($h - $p.Height) / 2
  $p.Line.Visible = -1; $p.Line.ForeColor.RGB = RGB 200 200 200
  return $p
}
function Table($s, $rows, $l, $t, $w, $h, $size = 11, $widths = $null) {
  $nr = $rows.Count; $nc = $rows[0].Count
  $tb = $s.Shapes.AddTable($nr, $nc, $l, $t, $w, $h).Table
  if ($widths) { for ($c = 0; $c -lt $nc; $c++) { $tb.Columns($c + 1).Width = $widths[$c] } }
  for ($r = 0; $r -lt $nr; $r++) {
    for ($c = 0; $c -lt $nc; $c++) {
      $cell = $tb.Cell($r + 1, $c + 1)
      $tr = $cell.Shape.TextFrame.TextRange
      $tr.Text = [string]$rows[$r][$c]; $tr.Font.Name = $FONT; $tr.Font.Size = $size
      $cell.Shape.TextFrame.MarginTop = 2; $cell.Shape.TextFrame.MarginBottom = 2
      if ($r -eq 0) { $cell.Shape.Fill.ForeColor.RGB = $BLUE; $tr.Font.Bold = 1; $tr.Font.Color.RGB = RGB 255 255 255 }
      else { $cell.Shape.Fill.ForeColor.RGB = $(if ($r % 2) { RGB 255 255 255 } else { $LIGHT }); $tr.Font.Color.RGB = RGB 30 30 30 }
    }
  }
  for ($r = 1; $r -le $nr; $r++) { $tb.Rows($r).Height = 10 }
  return $tb
}
$img = Join-Path $Src 'img'; $res = Join-Path $Src 'results'

#  ── 1. 표지 · GitHub ──────────────────────────────────────────────────────────
$s = $pres.Slides.Add(1, 12)
$bg = $s.Shapes.AddShape(1, 0, 0, $W, $H); $bg.Fill.ForeColor.RGB = $NAVY; $bg.Line.Visible = 0
$null = Text $s 60 70 840 50 '해양누리공원 USV 종합임무 자율 운항' 34 (RGB 255 255 255) 1
$null = Text $s 60 125 840 30 '캡스톤디자인 텀프로젝트 최종 발표 — Stateflow · Simulink 제어 + ROS 2 카메라 · 라이다 인지' 16 (RGB 200 215 240)
$box = $s.Shapes.AddShape(5, 60, 190, 840, 70); $box.Fill.ForeColor.RGB = RGB 255 255 255; $box.Line.Visible = 0
$g = Text $s 80 200 800 50 "GitHub  $Url" 24 $NAVY 1
$g.TextFrame.TextRange.Characters(9, $Url.Length).ActionSettings(1).Hyperlink.Address = $Url
$null = Text $s 60 285 840 140 ("저장소에 들어 있는 것`r" +
  "  •  발표자료  TP_발표.pptx`r" +
  "  •  녹화영상  video/TP_run_5x.mp4 (5 배속) · video/TP_run_full.mp4 (실시간) — 끊지 않은 한 번의 주행`r" +
  "  •  소스코드 원본  Simulink TP_1_vrx.slx · TP_0_offline.slx · build_tp_models.m · setup.m  /  ROS 2  perception/*.py`r" +
  "  •  README  ROS 2 쪽 · Simulink 쪽 실행 방법 · 파일별 기능") 15 (RGB 230 236 248)
$null = Text $s 60 470 840 30 '발표자 :' 16 (RGB 200 215 240)

#  ── 2. 결과 한눈에 ──────────────────────────────────────────────────────────
$s = NewSlide '결과 한눈에 — 한 번에 완주 · 접촉 0 · 7 분 안'
$null = Table $s @(
  @('항목', '결과'),
  @('녹화 주행 (2026-12-16)', '완주 417.4 s · 접촉 0 · 선체 최소 여유 1.07 m'),
  @('구간 1 ~ 7', '7 / 7 성공 — 게이트 6 · WP1 · 도킹 · 탐색 3 색 · WP2 · 장애물 · 종료'),
  @('반복 시행 5 회', '5 / 5 완주 · 접촉 0 · 평균 422.5 ± 1.3 s'),
  @('A 구간 · B 보너스', '40 / 40 · 20 / 20 (5 회 모두)'),
  @('실시간 계측 D4 ~ D7', '헤딩 2.4° · u 0.05 m/s · v 0.14 m/s · 위치 0.29 m (기준 모두 만족)'),
  @('인지', '도킹 베이 · 선회 방향 모두 카메라로 확정 · 장애물은 3D 라이다')
) 24 70 470 300 13 @(150, 320)
$null = Pic $s (Join-Path $Work 'map_end.png') 510 62 430 330
$null = Text $s 510 395 430 20 '녹화 주행 끝 GCS — 파랑 점선 계획 항로 (①~⑦) · 노랑 실제 GPS 항적' 11
$null = Text $s 24 425 900 100 ("•  센서 자리는 제공 배 그대로 (요구조건 7-5) — 카메라 1 · 3D 라이다 1 · GPS · IMU`r" +
  "•  판정은 가제보 참값 오도메트리로 (TP_judge.m), 제어는 GPS · IMU 항법으로 — 둘을 갈라서 원인을 숫자로 찾음`r" +
  "•  외부 PC · 수동 개입 · 구간 끊어 돌리기 없음") 14

#  ── 3. 시스템 구조 ──────────────────────────────────────────────────────────
$s = NewSlide '시스템 구조 — 인지는 파이썬, 판단 · 유도 · 제어 · 추력배분은 Simulink'
$null = Table $s @(
  @('층', '어디', '하는 일'),
  @('인지', 'ROS 2 파이썬 perception/', '카메라 · 라이다 → 방위 · 색 · 회피 방위만 냄 (제어 없음)'),
  @('임무', 'Stateflow 차트 하나', 'Mission 15 상태 · BayPick · TurnPick 병렬 영역'),
  @('유도', 'Simulink Guidance', 'LOS · 원 궤도 벡터필드 · 위치유지점 · 접안 · 기준 모델'),
  @('항법', 'Simulink NavGpsImu', 'GPS 위경도 → 북 · 동 (안테나 위치 보정), IMU → ψ · u · v · r'),
  @('제어', 'OuterLoop · InnerLoop', '위치 P → 속도 PI (u · v) · 선수각 P–D + 요레이트 FF'),
  @('추력배분', 'Thrusters', '서지 · 스웨이 · 요 → 좌 · 우 · 선수 추진기 3 개'),
  @('GCS', 'TP_gcs_tp.m', '위성지도 · 항적 · 모드 · 그래프 넷 — 지령은 내지 않음')
) 24 66 500 330 11 @(60, 150, 290)
$null = Pic $s (Join-Path $img 'TP_1_vrx.png') 540 62 400 400
$null = Text $s 24 420 500 100 ("ROS 2 토픽으로 맞물림`r" +
  "  /tp/gate · /tp/placard · /tp/buoy · /vfh/command  →  Simulink`r" +
  "  Simulink  →  /wamv/thrusters/{left,right,bow}/thrust · /usv/state/goal_enu") 13
$null = Text $s 540 465 400 30 'Simulink 최상위 TP_1_vrx (build_tp_models.m 로 생성)' 11

#  ── 4. Stateflow 미션 판단 ───────────────────────────────────────────────────
$s = NewSlide 'Stateflow 미션 판단 — 차트 하나가 전 구간을 돌림'
$null = Pic $s (Join-Path $img 'TP_1_vrx__MissionFSM.png') 24 62 420 460
$null = Table $s @(
  @('#', '상태', '끝나는 조건'),
  @('1', 'Gates', '게이트 6 통과 → WP1 접근점'),
  @('2', 'WP1_Hold', '5 m 링 안 · 0.1 m/s 이하 7 s'),
  @('3-6', 'ToDock · Dock · DockOut · TurnWest', '표식 베이에 옆걸음 진입 → 정지 → 복귀 → 서향'),
  @('7-10', 'ToRed · Search_Red/Green/Yellow', '카메라 색으로 방향 확정 → 1.05 바퀴'),
  @('11-12', 'ToWP2 · WP2_Hold', '5 m 링 안 · 7 s 정지'),
  @('13', 'Obstacle', '라이다 격자 경로 → 종료 게이트 앞'),
  @('14-15', 'ExitGate · Finish', '종료 게이트 통과 → 10 s 뒤 자동 정지')
) 460 66 480 300 11 @(45, 205, 230)
$null = Text $s 460 380 480 140 ("•  병렬 영역 BayPick — 표식 방위가 베이 셋 중 하나에 2 s 머물면 그 베이로 확정`r" +
  "•  병렬 영역 TurnPick — 부표 색 (빨강 · 초록 우현, 노랑 좌현) 이 같은 값으로 오면 확정`r" +
  "•  상태 번호가 모드 (LOS · 선회 · 위치유지 · 접안 · 회피) 를 고르고 GCS 에 그대로 찍힘`r" +
  "•  상태 전이 로그 = 임무 사슬 순서 (판정에서 확인)") 13

#  ── 5. 유도 · 제어 · 추력배분 ────────────────────────────────────────────────
$s = NewSlide '유도 · 제어 · 추력배분 — 전부 Simulink 안'
$null = Pic $s (Join-Path $img 'TP_1_vrx__OuterLoop.png') 24 62 450 200
$null = Pic $s (Join-Path $img 'TP_1_vrx__InnerLoop.png') 490 62 450 200
$null = Pic $s (Join-Path $img 'TP_1_vrx__Thrusters.png') 24 275 450 160
$null = Text $s 490 275 450 250 ("•  LOS (Δ 6 m) — 게이트 중심 · 웨이포인트를 이음. 게이트에서는 카메라 쌍 중심 방위로 선수각 보정 (무게 0.5 · 시상수 1 s)`r" +
  "•  원 궤도 벡터필드 — 반경 5 m, 수렴 이득 p_c 0.5, 방향은 카메라 색`r" +
  "•  위치유지 — 위치 P → 속도 PI, 선수추진기로 옆 방향까지 잡음`r" +
  "•  도킹 — 접근 → 자세 → 순수 옆걸음 (|u| ≤ 0.1 m/s) → 정지`r" +
  "•  선수각 기준 모델 (2 차 ωn 3 · ζ 1) — 지령 계단을 매끈하게 → D4 7.2° → 2.4°") 13
$null = Text $s 24 440 450 40 '위 : 바깥 고리 (위치 → 속도) · 안 고리 (속도 · 선수각)   아래 : 3 추진기 배분' 11

#  ── 6. 인지 (ROS 2) ─────────────────────────────────────────────────────────
$s = NewSlide '인지 — ROS 2 노드 넷 (카메라 3 · 라이다 1)'
$null = Table $s @(
  @('노드', '입력', '방법', '출력 토픽'),
  @('gate_detector.py', '전방 카메라', 'HSV 적 · 녹 덩어리 → 높이 · 면적이 맞는 가장 큰 쌍 → 중심 방위', '/tp/gate'),
  @('placard_detector.py', '전방 카메라', '도크 표식 띠에서 지정 모양 (초록 원) 찾기 → 방위', '/tp/placard'),
  @('search_detector.py', '전방 카메라', '가장 큰 부표의 색 → 규정 선회 방향', '/tp/buoy'),
  @('obstacle_avoider.py', '3D 라이다 점군', '점군을 월드 격자에 기억 → 매 스캔 격자 경로 재계획 → 회피 방위', '/vfh/command · /vfh/oa_flag')
) 24 66 912 200 12 @(150, 110, 492, 160)
$null = Pic $s (Join-Path $img 'TP_1_vrx__AvoidSeam.png') 24 290 440 200
$null = Text $s 490 290 446 230 ("•  노드는 방위 · 색만 냄 — 추력 · 제어 루프는 파이썬에 없음`r" +
  "•  2D scan 은 장애물 윗면 아래를 지나 벽이 끊겨 보였음 → 3D 점군 + 기억 격자로 바꿈`r" +
  "•  Simulink 의 Seam 블록이 0.5 s 안에 온 값만 '보임' 으로 받음 — 끊기면 LOS 로 돌아감`r" +
  "•  실행 : bash run_all.sh 가 가제보와 노드 넷을 함께 띄움") 13

#  ── 7. 녹화 영상 ────────────────────────────────────────────────────────────
$s = NewSlide '녹화 영상 (5 배속) — 출발선부터 종료 게이트까지 한 번에'
$v = $s.Shapes.AddMediaObject2((Join-Path $Work 'TP_run_5x.mp4'), 0, -1, 24, 62, 720, 405)
$v.MediaFormat.SetDisplayPictureFromFile((Join-Path $Work 'poster5x.png'))
$null = Text $s 760 62 180 420 ("왼쪽  가제보`r오른쪽  GCS`r`r" +
  "영상 시각 (5 배속 · 1 분 41 초)`r" +
  "0:03  출발 · 게이트 6`r" +
  "0:11  WP1 위치유지`r" +
  "0:15  도킹 (옆걸음)`r" +
  "0:30  탐색 빨강 · 초록 · 노랑`r" +
  "1:04  WP2 위치유지`r" +
  "1:11  장애물 구간`r" +
  "1:32  종료 게이트 · 완주`r`r" +
  "완주 417.4 s · 접촉 0`r5 배속  video/TP_run_5x.mp4`r실시간 원본  video/TP_run_full.mp4") 12
$null = Text $s 24 475 720 30 '실제 8 분 25 초를 5 배로 (화면 아래 5배속 표시) · 오른쪽 실시간 플롯이 함께 움직임 — 누르면 재생' 11

#  ── 8. GCS · 실시간 계측 ─────────────────────────────────────────────────────
$s = NewSlide 'GCS · 실시간 계측 — 위성지도 항적 · 선수방향 · 모드 · 지령 대비 실제'
$null = Pic $s (Join-Path $Work 'gcs_end.png') 24 60 470 470
$null = Table $s @(
  @('항목', '보이는 것', '녹화 주행 값 (기준)'),
  @('D1 항적', 'GPS 위경도 → Esri 위성지도, 자취가 선으로', '—'),
  @('D2 선수', '하늘색 선체 · 빨간 선수가 ψ 로 돌아감', '—'),
  @('D3 모드', 'Stateflow 상태 이름 · 모드 번호 글자', '—'),
  @('D4 헤딩', 'ψ_ref vs ψ', '2.38° (≤ 5°)'),
  @('D5 전진속도', 'u_cmd vs u', '0.050 m/s (≤ 0.2)'),
  @('D6 횡속도', 'v_cmd vs v (옆걸음 구간)', '0.136 m/s (≤ 0.15)'),
  @('D7 위치', 'x_ref vs x · y_ref vs y', '0.29 m (≤ 1.0)')
) 510 66 430 330 11 @(85, 205, 140)
$null = Text $s 510 410 430 110 ("•  GCS 는 모니터링 전용 — 지령을 내지 않음`r" +
  "•  Run 을 누르면 같이 뜸 (TP_gcs_tp.m, 모델의 Gcs 블록이 부름)`r" +
  "•  RMS 는 정상상태 구간 기준 (results/TP_vrx_report.md)") 12

#  ── 9. 반복 시행 · 실패 분석 ─────────────────────────────────────────────────
$s = NewSlide '반복 시행 5 회 · 안 됐던 것과 고친 것'
$null = Table $s @(
  @('시행', '총 시간 [s]', '접촉', '최소 여유 [m]', 'A / B', 'D4 [°]'),
  @('1', '421.4', '0', '1.03', '40 / 20', '2.35'),
  @('2', '422.8', '0', '0.97', '40 / 20', '2.37'),
  @('3', '421.4', '0', '0.88', '40 / 20', '2.45'),
  @('4', '424.6', '0', '0.87', '40 / 20', '2.45'),
  @('5', '422.0', '0', '1.04', '40 / 20', '2.37'),
  @('평균', '422.5 ± 1.3', '0', '—', '5 / 5 완주', '—')
) 24 66 420 240 12
$null = Table $s @(
  @('증상', '원인', '고친 것'),
  @('장애물 벽이 끊겨 보임', '2D scan 이 윗면 아래로 지나감', '3D 점군 + 기억 격자'),
  @('GPS 항법 첫 시행에 부표 접촉', '구독 큐가 묵은 위치 (0.4 s 지연)', '큐 깊이 1'),
  @('헤딩 RMS 7.2°', '지령이 계단처럼 튐', '선수각 기준 모델 → 2.4°'),
  @('탐색 원이 네모꼴, 부표 2.8 m', 'p_c 작음 · 정상오차', 'p_c 0.5 · 게인 · FF'),
  @('출발 직후 1 번 게이트 접촉', '밀린 자리에서 옆의 출발점을 쫓음', '첫 점 4 m 안이면 건너뜀'),
  @('5 번 게이트 부표 0.04 m', '카메라 쌍 깜박임 → 지령 튐', '카메라를 LOS 보정으로 (0.5 · 1 s)')
) 460 66 480 330 10 @(150, 165, 165)
$null = Text $s 24 320 420 200 ("•  가제보 한 번 띄우고 시행마다 출발선에 놓고 끝까지 (tools/run_trials.sh 5)`r" +
  "•  일곱 구간 모두 5 / 5 성공 — 집계표 results/TP_trials.md`r" +
  "•  배운 것 : 접촉은 모두 지령이 계단처럼 튀는 곳에서 났음 → 지령을 연속으로") 13

#  ── 10. 채점표 (자체 평가) ───────────────────────────────────────────────────
$s = NewSlide '채점표 — 스스로 평가한 점수'
$null = Table $s @(
  @('구분', '항목', '배점', '자체 점수', '근거'),
  @('A 구간 완수', 'A1 6 · A2 4 · A3 4 · A4 8 · A5 9 · A6 9', '40', '40', '판정 TP_judge — 게이트 6/6 · 링 · 베이 2 · 3 색 방향 일치 · 접촉 0'),
  @('B 완주 · 방식', 'B1 8 · B2 4 · B3 6 · B4 2', '20', '20', '완주 · 3 색 · 옆걸음 (자세 1.1° · |u| 0.06 · |v|>0.3 15.7 s) · 417 s'),
  @('C 필수 방식', 'C1 6 · C2 5 · C3 3', '14', '14', '차트 하나 · 전이 순서 일치 · 제어는 Simulink · 추진기 3 토픽'),
  @('D GCS · 계측', 'D1 4 · D2 2 · D3 2 · D4~D7 8', '16', '16', '위성지도 항적 · 선수 · 모드 · D4 2.4° · D5 0.05 · D6 0.14 · D7 0.29'),
  @('E 제출 · 재현 · 발표', 'E1 4 · E2 3 · E3 3', '10', '10', 'GitHub clone · run_all.sh + Simulink Run · 5 분 발표'),
  @('기본 소계', '', '100', '100', ''),
  @('F 가산', 'LLM · VLM · 음성 · 강화학습', '+50', '0', '시도하지 않음'),
  @('합계', '', '150', '100', '')
) 24 66 912 360 12 @(120, 235, 50, 70, 437)
$null = Text $s 24 440 912 70 ("•  A · B 는 녹화 주행과 5 회 시행 모두 같은 점수 (40 · 20)`r" +
  "•  근거 숫자는 results/TP_vrx_report.md · results/TP_trials.md") 13

$out = Join-Path $Work 'TP_발표.pptx'
$pres.SaveAs($out)
$pres.Close(); $pp.Quit()
Write-Output "saved $out"
