#  발표 PPT 만들기 — 채점 항목 (A ~ E) 순서로 10 장. Windows PowerPoint 를 COM 으로 조종
#    powershell -ExecutionPolicy Bypass -File make_ppt.ps1 -Src <TP_solution 폴더> -Work <작업 폴더> -Url <GitHub 주소>
#    작업 폴더에 TP_run_5x.mp4 · poster5x.png · gcs_end.png 가 있어야 함 (녹화 영상에서 뽑은 것)
param([string]$Src, [string]$Work, [string]$Url)
$ErrorActionPreference = 'Stop'

$W = 960; $H = 540
function RGB($r,$g,$b) { return $r + 256*$g + 65536*$b }
$NAVY = RGB 22 38 74; $INK = RGB 33 37 41; $SUB = RGB 95 102 112; $LINE = RGB 210 215 222
$WHITE = RGB 255 255 255; $ZEBRA = RGB 244 246 250; $OK = RGB 22 140 70
$CA = RGB 37 99 235; $CB = RGB 22 140 70; $CC = RGB 124 58 237; $CD = RGB 217 119 6; $CE = RGB 13 148 136
$FONT = '맑은 고딕'
$TOTAL = 10

$pp = New-Object -ComObject PowerPoint.Application
$pres = $pp.Presentations.Add(0)
$pres.PageSetup.SlideWidth = $W; $pres.PageSetup.SlideHeight = $H

function Font($r, $size, $color, $bold = 0) {
  $r.Font.Name = $FONT; $r.Font.NameFarEast = $FONT; $r.Font.Size = $size; $r.Font.Color.RGB = $color; $r.Font.Bold = $bold
}
function Text($s, $l, $t, $w, $h, $txt, $size = 18, $color = $INK, $bold = 0, $align = 1) {
  $b = $s.Shapes.AddTextbox(1, $l, $t, $w, $h)
  $b.TextFrame.WordWrap = -1; $b.TextFrame.AutoSize = 0
  $r = $b.TextFrame.TextRange; $r.Text = $txt; Font $r $size $color $bold
  $r.ParagraphFormat.Alignment = $align; $r.ParagraphFormat.SpaceAfter = 6
  return $b
}
#  글머리 — 줄마다 "•" 를 붙임
function Bullets($s, $l, $t, $w, $h, $lines, $size = 18) {
  $b = Text $s $l $t $w $h (($lines | ForEach-Object { "•  $_" }) -join "`r") $size $INK
  $b.TextFrame.TextRange.ParagraphFormat.SpaceAfter = 10
  return $b
}
function Box($s, $l, $t, $w, $h, $txt, $fill, $fg = $WHITE, $size = 16, $bold = 1, $shape = 5) {
  $b = $s.Shapes.AddShape($shape, $l, $t, $w, $h)
  $b.Fill.ForeColor.RGB = $fill; $b.Line.Visible = 0
  $tf = $b.TextFrame; $tf.WordWrap = -1; $tf.MarginLeft = 6; $tf.MarginRight = 6; $tf.VerticalAnchor = 3
  $r = $tf.TextRange; $r.Text = $txt; Font $r $size $fg $bold; $r.ParagraphFormat.Alignment = 2
  return $b
}
function Arrow($s, $x1, $y1, $x2, $y2, $color = $SUB) {
  $a = $s.Shapes.AddLine($x1, $y1, $x2, $y2)
  $a.Line.ForeColor.RGB = $color; $a.Line.Weight = 2.25; $a.Line.EndArrowheadStyle = 2
  return $a
}
function Pic($s, $path, $l, $t, $w, $h, $border = 1) {
  $p = $s.Shapes.AddPicture($path, 0, -1, $l, $t)
  $k = [Math]::Min($w / $p.Width, $h / $p.Height)
  $p.LockAspectRatio = -1; $p.Width = $p.Width * $k
  $p.Left = $l + ($w - $p.Width) / 2; $p.Top = $t + ($h - $p.Height) / 2
  if ($border) { $p.Line.Visible = -1; $p.Line.ForeColor.RGB = $LINE }
  return $p
}
#  큰 숫자 카드 — 값 (크게) + 설명
function Card($s, $l, $t, $w, $h, $value, $label, $color) {
  $bg = $s.Shapes.AddShape(5, $l, $t, $w, $h); $bg.Fill.ForeColor.RGB = $ZEBRA; $bg.Line.Visible = 0
  $bg.Adjustments.Item(1) = 0.08
  $bar = $s.Shapes.AddShape(1, $l, $t + 8, 5, $h - 16); $bar.Fill.ForeColor.RGB = $color; $bar.Line.Visible = 0
  $null = Text $s ($l + 14) ($t + 6) ($w - 20) ($h * 0.55) $value 28 $color 1
  $null = Text $s ($l + 14) ($t + $h * 0.55) ($w - 20) ($h * 0.45) $label 13 $SUB
}
function Table($s, $rows, $l, $t, $w, $widths, $size = 15, $head = $NAVY, $rowh = 26) {
  $nr = $rows.Count; $nc = $rows[0].Count
  $tb = $s.Shapes.AddTable($nr, $nc, $l, $t, $w, $nr * $rowh).Table
  for ($c = 0; $c -lt $nc; $c++) { $tb.Columns($c + 1).Width = $widths[$c] }
  for ($r = 0; $r -lt $nr; $r++) {
    for ($c = 0; $c -lt $nc; $c++) {
      $cell = $tb.Cell($r + 1, $c + 1); $tf = $cell.Shape.TextFrame
      $tf.MarginTop = 4; $tf.MarginBottom = 4; $tf.MarginLeft = 7; $tf.MarginRight = 7; $tf.VerticalAnchor = 3
      $tr = $tf.TextRange; $tr.Text = [string]$rows[$r][$c]
      if ($r -eq 0) { $cell.Shape.Fill.ForeColor.RGB = $head; Font $tr ($size - 1) $WHITE 1 }
      else { $cell.Shape.Fill.ForeColor.RGB = $(if ($r % 2) { $WHITE } else { $ZEBRA }); Font $tr $size $INK }
    }
  }
  for ($r = 1; $r -le $nr; $r++) { $tb.Rows($r).Height = $rowh }
  return $tb
}
#  표의 한 열을 가운데 맞춤 · 강조색
function ColStyle($tb, $col, $color, $bold = 1) {
  for ($r = 2; $r -le $tb.Rows.Count; $r++) {
    $tr = $tb.Cell($r, $col).Shape.TextFrame.TextRange
    $tr.ParagraphFormat.Alignment = 2; $tr.Font.Color.RGB = $color; $tr.Font.Bold = $bold
  }
  $tb.Cell(1, $col).Shape.TextFrame.TextRange.ParagraphFormat.Alignment = 2
}
#  본문 쪽 — 제목 띠 + 오른쪽 위 채점 항목 칩
function NewSlide($title, $chip = '', $chipColor = $CA) {
  $s = $pres.Slides.Add($pres.Slides.Count + 1, 12)
  $bar = $s.Shapes.AddShape(1, 0, 0, $W, 58); $bar.Fill.ForeColor.RGB = $NAVY; $bar.Line.Visible = 0
  $null = Text $s 26 10 650 42 $title 26 $WHITE 1
  if ($chip) { $null = Box $s 700 13 230 32 $chip $chipColor $WHITE 15 1 }
  $null = Text $s 880 518 70 18 "$($pres.Slides.Count) / $TOTAL" 10 $SUB 0 3
  return $s
}
$img = Join-Path $Src 'img'; $res = Join-Path $Src 'results'

#  ── 1. 표지 ─────────────────────────────────────────────────────────────────
$s = $pres.Slides.Add(1, 12)
$bg = $s.Shapes.AddShape(1, 0, 0, $W, $H); $bg.Fill.ForeColor.RGB = $NAVY; $bg.Line.Visible = 0
$null = Text $s 60 80 840 40 '캡스톤디자인 텀프로젝트 최종 발표' 18 (RGB 170 190 225)
$null = Text $s 60 112 840 60 '해양누리공원 USV 종합임무 자율 운항' 38 $WHITE 1
$null = Text $s 60 172 840 30 'Stateflow 임무 판단 · Simulink 유도 · 제어 · 추력배분 + ROS 2 카메라 · 라이다 인지' 17 (RGB 200 212 235)
$card = $s.Shapes.AddShape(5, 60, 236, 840, 78); $card.Fill.ForeColor.RGB = $WHITE; $card.Line.Visible = 0; $card.Adjustments.Item(1) = 0.12
$null = Text $s 84 244 120 24 'GitHub' 14 $SUB 1
$g = Text $s 84 266 800 36 $Url 24 $CA 1
$g.TextFrame.TextRange.ActionSettings(1).Hyperlink.Address = $Url
$null = Text $s 60 340 840 100 ("발표자료  TP_발표.pptx      녹화영상  video/TP_run_5x.mp4 (5 배속) · TP_run_full.mp4`r" +
  "소스코드  TP_1_vrx.slx · build_tp_models.m · setup.m  /  perception/*.py (ROS 2)`r" +
  "README  ROS 2 쪽 · Simulink 쪽 실행 방법 · 파일별 기능") 15 (RGB 215 225 242)
$null = Text $s 60 470 840 30 '발표자 :' 18 (RGB 215 225 242)

#  ── 2. 한눈에 — 구조와 결과 ───────────────────────────────────────────────────
$s = NewSlide '한눈에 보기 — 구조와 결과'
Card $s 30 76 214 86 '417.4 s' '한 번에 완주 (기준 7 분 30 초)' $CB
Card $s 258 76 214 86 '0 회' '부표 · 장애물 접촉' $CA
Card $s 486 76 214 86 '5 / 5' '반복 시행 5 회 모두 완주' $CE
Card $s 714 76 214 86 '100 점' '자체 채점 (기본 100 점 만점)' $CC
$y = 210
$null = Box $s 30 $y 150 76 "ROS 2 인지`r카메라 · 라이다" (RGB 71 85 105) $WHITE 15
$null = Box $s 214 $y 150 76 "Stateflow`r임무 판단" $CC $WHITE 15
$null = Box $s 398 $y 150 76 "Simulink`r유도 · 제어" $CA $WHITE 15
$null = Box $s 582 $y 150 76 "Simulink`r추력배분" $CA $WHITE 15
$null = Box $s 766 $y 162 76 "추진기 3 개`r좌 · 우 · 선수" $CB $WHITE 15
$null = Arrow $s 182 ($y + 38) 212 ($y + 38); $null = Arrow $s 366 ($y + 38) 396 ($y + 38)
$null = Arrow $s 550 ($y + 38) 580 ($y + 38); $null = Arrow $s 734 ($y + 38) 764 ($y + 38)
$null = Box $s 398 ($y + 104) 334 44 'GPS · IMU 항법 (Simulink NavGpsImu)' $ZEBRA $INK 14 0
$null = Arrow $s 565 ($y + 102) 565 ($y + 80)
$null = Box $s 30 ($y + 104) 334 44 'GCS — 위성지도 · 모드 · 그래프 (지령 없음)' $ZEBRA $INK 14 0
Bullets $s 30 385 900 130 @(
  'ROS 2 노드는 방위 · 색 · 회피 방위만 토픽으로 넘김 — 판단 · 제어 루프는 모두 Simulink',
  '판정은 가제보 참값, 제어는 GPS · IMU 항법 — 둘을 갈라 원인을 숫자로 찾음',
  '센서 자리는 제공 배 그대로 · 외부 PC · 수동 개입 없음') 16 | Out-Null

#  ── 3. A 구간 완수 ───────────────────────────────────────────────────────────
$s = NewSlide 'A. 구간 완수 — 구간마다 쓴 알고리즘' 'A  40 / 40 점' $CA
$tb = Table $s @(
  @('항목', '알고리즘', '녹화 주행 결과', '점수'),
  @('A1 항로추종', '카메라로 적 · 녹 부표 쌍 중심 방위 → LOS 선수각 보정', '게이트 6 / 6 · 중심 오차 1 m 안', '6 / 6'),
  @('A2 · A3 위치유지', 'GPS · IMU 항법 → 위치 P → 속도 PI + 선수추진기', '링 안 8.1 · 8.2 s 정지 · RMS 0.29 m', '8 / 8'),
  @('A4 도킹', '카메라로 지정 표식 (초록 원) 찾기 → 베이 확정 → 옆걸음 진입', '베이 2 선택 · 진입 · 정지', '8 / 8'),
  @('A5 탐색 3 색', '카메라 색 → 선회 방향 → 벡터필드 원 궤도 (반경 5 m)', '3 색 1 바퀴씩 · 방향 일치', '9 / 9'),
  @('A6 장애물', '3D 라이다 점군 → 기억 격자 → 매 스캔 경로 재계획', '접촉 0 · 경계 여유 6.5 m', '9 / 9')
) 30 78 900 @(150, 400, 270, 80) 15 $NAVY 54
ColStyle $tb 4 $OK
for ($r = 2; $r -le 6; $r++) { $tb.Cell($r, 1).Shape.TextFrame.TextRange.Font.Bold = 1 }
Bullets $s 30 420 900 100 @(
  '카메라가 놓치면 지도 LOS 로 돌아감 — 끊겨도 멈추지 않음',
  '유지점은 부표에서 4 m 이상 비켜 둠 (제자리 회전 때 선체 모서리 2.74 m)') 16 | Out-Null

#  ── 4. B 완주 · 방식 ─────────────────────────────────────────────────────────
$s = NewSlide 'B. 완주 · 방식 — 끊지 않고 한 번에' 'B  20 / 20 점' $CB
$null = Pic $s (Join-Path $res 'TP_vrx_map.png') 24 70 470 410
$null = Text $s 24 484 470 24 '녹화 주행 항적 — 구간마다 색 (1 Gates ~ 15 Finish)' 12 $SUB
$tb = Table $s @(
  @('항목', '기준', '결과', '점수'),
  @('B1 완주', '구간 1 ~ 7 연속', '완주', '8'),
  @('B2 3 색 선회', '셋 다 1 회전 + 방향', '3 / 3', '4'),
  @('B3 옆걸음', '자세 ≤ 5°', '1.1°', '6'),
  @('', '최대 |u| ≤ 0.25', '0.06 m/s', ''),
  @('', '|v| > 0.3 이 2 s 이상', '15.7 s', ''),
  @('B4 시간', '7 분 30 초 안', '417.4 s', '2')
) 510 78 425 @(115, 165, 90, 55) 15 $CB 44
ColStyle $tb 3 $OK; ColStyle $tb 4 $OK
$null = $tb.Cell(4, 1).Merge($tb.Cell(6, 1)); $null = $tb.Cell(4, 4).Merge($tb.Cell(6, 4))
Bullets $s 510 400 425 110 @(
  '순수 옆걸음 — 선수추진기로 v 만 내고 u · 선수각은 묶음',
  '5 회 반복 시행도 모두 B 20 점') 15 | Out-Null

#  ── 5. C1 Stateflow ──────────────────────────────────────────────────────────
$s = NewSlide 'C1. Stateflow — 차트 하나가 전 구간을 돌림' 'C1  6 / 6 점' $CC
$null = Pic $s (Join-Path $img 'TP_1_vrx__MissionFSM.png') 24 70 400 455
$chain = @('Gates', 'WP1_Hold', 'ToDock', 'Dock', 'DockOut', 'TurnWest', 'ToRed', 'Search_Red', 'Search_Green', 'Search_Yellow', 'ToWP2', 'WP2_Hold', 'Obstacle', 'ExitGate', 'Finish')
$null = Text $s 445 72 490 26 'Mission 영역 — 15 상태를 차례로' 17 $CC 1
for ($i = 0; $i -lt 15; $i++) {
  $c = $i % 3; $r = [Math]::Floor($i / 3)
  $null = Box $s (445 + $c * 165) (104 + $r * 40) 155 32 "$($i + 1)  $($chain[$i])" $ZEBRA $INK 13 0
}
Bullets $s 445 312 490 210 @(
  '병렬 영역 BayPick — 표식 방위로 베이 확정',
  '병렬 영역 TurnPick — 부표 색으로 선회 방향 확정',
  '상태가 모드 (LOS · 선회 · 위치유지 · 접안 · 회피) 를 고름',
  '상태 전이 로그 = 임무 사슬 순서 (판정에서 확인)') 16 | Out-Null

#  ── 6. C2 · C3 Simulink 제어 · 3 추진기 ──────────────────────────────────────
$s = NewSlide 'C2 · C3. 유도 · 제어 · 배분은 전부 Simulink' 'C2 · C3  8 / 8 점' $CC
$y = 82
$null = Box $s 30 $y 170 70 "Guidance`rLOS · 원 궤도 · 접안" $CA $WHITE 15
$null = Box $s 236 $y 170 70 "기준 모델`r선수각 2 차 필터" $CA $WHITE 15
$null = Box $s 442 $y 170 70 "OuterLoop`r위치 P → 속도" $CA $WHITE 15
$null = Box $s 648 $y 170 70 "InnerLoop`rPI u · PI v · P–D ψ" $CA $WHITE 15
$null = Arrow $s 202 ($y + 35) 234 ($y + 35); $null = Arrow $s 408 ($y + 35) 440 ($y + 35); $null = Arrow $s 614 ($y + 35) 646 ($y + 35)
$null = Arrow $s 733 ($y + 72) 733 ($y + 100)
$null = Box $s 648 ($y + 102) 170 56 "추력배분`rX · Y · N → 3 개" $CB $WHITE 15
$null = Arrow $s 646 ($y + 130) 602 ($y + 130)
$null = Box $s 400 ($y + 102) 200 56 "/wamv/thrusters/`rleft · right · bow" (RGB 71 85 105) $WHITE 14
$null = Pic $s (Join-Path $img 'TP_1_vrx__InnerLoop.png') 30 ($y + 102) 350 250
$null = Text $s 30 ($y + 356) 350 22 'Simulink InnerLoop — 속도 · 선수각 제어 + 배분' 12 $SUB
Bullets $s 400 ($y + 180) 535 250 @(
  'C2  유도 · 제어 · 배분 모두 Simulink 블록',
  'C2  파이썬은 방위 · 색만 — 제어 루프 없음',
  'C3  좌 · 우 · 선수 추진기 토픽 셋 모두 씀',
  '선수각 기준 모델 — 헤딩 RMS 7.2° → 2.4°') 16 | Out-Null

#  ── 7. D GCS · 실시간 계측 ───────────────────────────────────────────────────
$s = NewSlide 'D. GCS · 실시간 계측' 'D  16 / 16 점' $CD
$null = Pic $s (Join-Path $Work 'gcs_end.png') 24 70 430 450
$null = Text $s 470 72 465 24 'D1 ~ D3  위성지도 GCS' 17 $CD 1
Bullets $s 470 102 465 110 @(
  'D1  GPS 위경도 → 위성지도, 항적이 선으로 남음',
  'D2  선체 아이콘이 실제 선수각으로 돌아감',
  'D3  Stateflow 상태 · 모드 번호를 글자로') 15 | Out-Null
$null = Text $s 470 222 465 24 'D4 ~ D7  지령 대비 실제 (녹화 주행 RMS)' 17 $CD 1
$tb = Table $s @(
  @('항목', '겹쳐 그린 것', '결과', '기준'),
  @('D4 헤딩', 'ψ_cmd · ψ', '2.38°', '≤ 5°'),
  @('D5 전진속도', 'u_cmd · u', '0.050 m/s', '≤ 0.2'),
  @('D6 횡속도', 'v_cmd · v', '0.136 m/s', '≤ 0.15'),
  @('D7 위치', 'x · y', '0.29 m', '≤ 1.0')
) 470 254 465 @(115, 125, 125, 100) 15 $CD 40
ColStyle $tb 3 $OK; ColStyle $tb 4 $SUB 0
$null = Text $s 470 466 465 40 'GCS 는 모니터링 전용 — Run 하면 함께 뜨고 지령은 내지 않음' 14 $SUB

#  ── 8. 녹화 영상 ────────────────────────────────────────────────────────────
$s = NewSlide '녹화 영상 — 출발선부터 종료까지 한 번에' '5 배속 · 1 분 41 초' (RGB 190 40 40)
$v = $s.Shapes.AddMediaObject2((Join-Path $Work 'TP_run_5x.mp4'), 0, -1, 24, 70, 720, 405)
$v.MediaFormat.SetDisplayPictureFromFile((Join-Path $Work 'poster5x.png'))
$tb = Table $s @(
  @('영상', '구간'),
  @('0:03', '게이트 6'),
  @('0:11', 'WP1 유지'),
  @('0:15', '도킹'),
  @('0:30', '탐색 3 색'),
  @('1:04', 'WP2 유지'),
  @('1:11', '장애물'),
  @('1:32', '종료 · 완주')
) 760 70 175 @(60, 115) 15 $NAVY 34
$null = Text $s 760 360 175 120 ("왼쪽 가제보`r오른쪽 GCS · 그래프`r`r완주 417.4 s`r접촉 0") 14 $SUB
$null = Text $s 24 484 720 24 '누르면 재생 — 실제 8 분 25 초 (원본 video/TP_run_full.mp4)' 13 $SUB

#  ── 9. E 재현성 · 반복 시행 ──────────────────────────────────────────────────
$s = NewSlide 'E. 재현성 — 스크립트 + Simulink Run' 'E  10 / 10 점' $CE
$null = Text $s 30 74 430 26 '그대로 돌리는 순서' 18 $CE 1
$steps = @(@('1', 'WSL', 'bash run_all.sh', '가제보 · 배 · 인지 노드 넷'),
           @('2', 'MATLAB', 'setup → TP_1_vrx 열기', '모델 준비 (1 분)'),
           @('3', 'WSL', 'bash release.sh', '배를 풀고 출발선에 놓음'),
           @('4', 'MATLAB', 'Run', '끝나면 판정 · 보고서 자동'))
for ($i = 0; $i -lt 4; $i++) {
  $yy = 108 + $i * 74
  $null = Box $s 30 $yy 44 60 $steps[$i][0] $CE $WHITE 22 1 9
  $null = Text $s 84 ($yy + 2) 380 30 ("$($steps[$i][1])   " + $steps[$i][2]) 17 $INK 1
  $null = Text $s 84 ($yy + 32) 380 26 $steps[$i][3] 14 $SUB
}
$null = Text $s 490 74 445 26 '반복 시행 5 회 (같은 순서)' 18 $CE 1
$tb = Table $s @(
  @('시행', '총 시간', '접촉', 'A / B'),
  @('1', '421.4 s', '0', '40 / 20'),
  @('2', '422.8 s', '0', '40 / 20'),
  @('3', '421.4 s', '0', '40 / 20'),
  @('4', '424.6 s', '0', '40 / 20'),
  @('5', '422.0 s', '0', '40 / 20'),
  @('평균', '422.5 ± 1.3 s', '0', '5 / 5 완주')
) 490 108 445 @(80, 145, 80, 140) 15 $CE 36
ColStyle $tb 3 $OK
Bullets $s 490 380 445 140 @(
  'E1  git clone 해서 모델을 처음부터 만들어 완주 확인',
  'E2  README — ROS 2 쪽 · Simulink 쪽 실행 방법',
  '일곱 구간 모두 5 / 5 성공 (results/TP_trials.md)') 14 | Out-Null

#  ── 10. 채점표 ──────────────────────────────────────────────────────────────
$s = NewSlide '채점표 — 스스로 평가한 점수'
$tb = Table $s @(
  @('구분', '세부', '배점', '자체 점수'),
  @('A  구간 완수', 'A1 6 · A2 4 · A3 4 · A4 8 · A5 9 · A6 9', '40', '40'),
  @('B  완주 · 방식 보너스', 'B1 8 · B2 4 · B3 6 · B4 2', '20', '20'),
  @('C  필수 구현 방식', 'C1 Stateflow 6 · C2 Simulink 5 · C3 3 추진기 3', '14', '14'),
  @('D  GCS · 실시간 계측', 'D1 4 · D2 2 · D3 2 · D4 ~ D7 각 2', '16', '16'),
  @('E  제출물 · 재현성 · 발표', 'E1 4 · E2 3 · E3 3', '10', '10'),
  @('기본 합계', '', '100', '100'),
  @('F  가산 (LLM · VLM · 음성 · 강화학습)', '시도하지 않음', '+ 50', '0'),
  @('총점', '', '150', '100')
) 30 76 900 @(300, 400, 90, 110) 17 $NAVY 44
ColStyle $tb 3 $SUB 0; ColStyle $tb 4 $OK
foreach ($r in 7, 9) { for ($c = 1; $c -le 4; $c++) { $cl = $tb.Cell($r, $c); $cl.Shape.Fill.ForeColor.RGB = RGB 226 232 244; $cl.Shape.TextFrame.TextRange.Font.Bold = 1 } }
$tb.Cell(9, 4).Shape.TextFrame.TextRange.Font.Size = 22
$null = Text $s 30 486 900 30 '근거 — results/TP_vrx_report.md (녹화 주행) · results/TP_trials.md (5 회 시행)' 13 $SUB

$out = Join-Path $Work 'TP_발표.pptx'
$pres.SaveAs($out)
$pres.Close(); $pp.Quit()
Write-Output "saved $out"
