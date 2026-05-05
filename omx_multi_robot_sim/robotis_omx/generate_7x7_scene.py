from pathlib import Path
import re

BASE = Path("multi_robot_scene.xml")
OUT = Path("multi_robot_scene_7x7.xml")

GRID_SIZE = 7
ROBOT_GRID = GRID_SIZE - 1
STEP = 0.4
WORLD_SIZE = GRID_SIZE * STEP  # 2.8

text = BASE.read_text()

# ------------------------------------------------------------
# 1) floor / grid line / zone block 교체
# 기존 worldbody 안에서 floor line부터 Zone 25 끝 site까지 교체
# ------------------------------------------------------------

start_pat = r'    <geom name="floor".*?\n'
start_match = re.search(start_pat, text)
if not start_match:
    raise RuntimeError("floor geom not found")

# Zone 25 label site 끝까지 잡기
end_pat = r'    <site name="zone_25_label".*?\n'
end_match = re.search(end_pat, text)
if not end_match:
    raise RuntimeError("zone_25_label site not found")

replace_start = start_match.start()
replace_end = end_match.end()

def rgba_for_zone(row, col):
    # 기존처럼 체커보드 느낌 유지
    if (row + col) % 2 == 0:
        return "0.75 0.82 0.90 1"
    return "0.55 0.65 0.78 1"

lines = []

# floor
lines.append(f'    <geom name="floor" size="{WORLD_SIZE/2:.3f} {WORLD_SIZE/2:.3f} 0.05" type="plane" rgba="0.4 0.45 0.5 1"/>')
lines.append("")

# horizontal grid lines: y = 0.0 ~ 2.8
for i in range(GRID_SIZE + 1):
    y = i * STEP
    lines.append(
        f'    <geom type="box" size="{WORLD_SIZE/2:.3f} 0.002 0.002" '
        f'pos="{WORLD_SIZE/2:.3f} {y:.3f} 0.002" rgba="0.3 0.3 0.3 1" contype="0" conaffinity="0"/>'
    )

# vertical grid lines: x = 0.0 ~ 2.8
for i in range(GRID_SIZE + 1):
    x = i * STEP
    lines.append(
        f'    <geom type="box" size="0.002 {WORLD_SIZE/2:.3f} 0.002" '
        f'pos="{x:.3f} {WORLD_SIZE/2:.3f} 0.002" rgba="0.3 0.3 0.3 1" contype="0" conaffinity="0"/>'
    )

lines.append("")

# zones: row-major, top row first
zone_id = 1
for row in range(GRID_SIZE):
    y = WORLD_SIZE - STEP / 2 - row * STEP
    for col in range(GRID_SIZE):
        x = STEP / 2 + col * STEP
        rgba = rgba_for_zone(row, col)
        lines.append(f"    <!-- Zone {zone_id} -->")
        lines.append(
            f'    <geom name="zone_{zone_id}" type="box" size="0.1980 0.1980 0.001"'
        )
        lines.append(
            f'          pos="{x:.3f} {y:.3f} 0.001" rgba="{rgba}" contype="0" conaffinity="0"/>'
        )
        lines.append(
            f'    <site name="zone_{zone_id}_label" type="sphere" size="0.001"'
        )
        lines.append(
            f'          pos="{x:.3f} {y:.3f} 0.01" rgba="0 0 0 0"/>'
        )
        lines.append("")
        zone_id += 1

new_grid_block = "\n".join(lines) + "\n"

text = text[:replace_start] + new_grid_block + text[replace_end:]

# ------------------------------------------------------------
# 2) robot body block 교체
# r1_link0 시작부터 마지막 robot r16_link0 body 끝까지 추출 후,
# r1 템플릿 기반으로 r1~r36 생성
# ------------------------------------------------------------

# r1 body 시작
r1_match = re.search(r'    <body name="r1_link0" pos="[^"]+" childclass="omx">', text)
if not r1_match:
    raise RuntimeError("r1_link0 body not found")

# r16 body 시작
r16_match = re.search(r'    <body name="r16_link0" pos="[^"]+" childclass="omx">', text)
if not r16_match:
    raise RuntimeError("r16_link0 body not found")

robot_block_start = r1_match.start()

# r16 body 끝을 찾기 위해 r16 시작 이후 다음 top-level body/geom/object 또는 worldbody 끝 전까지
# 현재 r16은 마지막 robot이고 그 뒤에 cube/objects가 있을 가능성이 있으므로,
# r16 시작부터 indentation 4칸짜리 다음 "<body name=" 또는 "<geom name="obj" 등을 안전하게 탐색
after_r16 = text[r16_match.start():]
next_top = re.search(r'\n    <(?:body|geom|site|light|camera) ', after_r16[1:])
if next_top:
    robot_block_end = r16_match.start() + 1 + next_top.start()
else:
    wb_end = text.find("  </worldbody>", r16_match.start())
    if wb_end == -1:
        raise RuntimeError("</worldbody> not found")
    robot_block_end = wb_end

old_robot_block = text[robot_block_start:robot_block_end]

# r1 템플릿만 추출: r1 시작부터 r2 시작 전
r2_match = re.search(r'    <body name="r2_link0" pos="[^"]+" childclass="omx">', old_robot_block)
if not r2_match:
    raise RuntimeError("r2_link0 body not found inside robot block")

r1_template = old_robot_block[:r2_match.start()]

def robot_pos(robot_id):
    idx = robot_id - 1
    row = idx // ROBOT_GRID
    col = idx % ROBOT_GRID
    x = STEP * (col + 1)
    y = WORLD_SIZE - STEP * (row + 1)
    return x, y

robot_blocks = []
for rid in range(1, ROBOT_GRID * ROBOT_GRID + 1):
    x, y = robot_pos(rid)
    block = r1_template

    # r1_ prefix를 r{rid}_로 변경
    block = re.sub(r'\br1_', f'r{rid}_', block)

    # 혹시 actuator/joint/site 등에서 r1이 단독으로 있으면 보존적으로 처리
    block = block.replace('name="r1_', f'name="r{rid}_')
    block = block.replace('joint="r1_', f'joint="r{rid}_')
    block = block.replace('body="r1_', f'body="r{rid}_')
    block = block.replace('site="r1_', f'site="r{rid}_')
    block = block.replace('geom="r1_', f'geom="r{rid}_')

    # link0 pos 교체
    block = re.sub(
        r'(<body name="r\d+_link0" pos=")[^"]+(" childclass="omx">)',
        rf'\g<1>{x:.3f} {y:.3f} 0\2',
        block,
        count=1,
    )

    robot_blocks.append(block.rstrip())

new_robot_block = "\n\n".join(robot_blocks) + "\n\n"

text = text[:robot_block_start] + new_robot_block + text[robot_block_end:]

# ------------------------------------------------------------
# 3) statistic center/extent 조정
# ------------------------------------------------------------
text = re.sub(
    r'<statistic center="[^"]+" extent="[^"]+"/>',
    f'<statistic center="{WORLD_SIZE/2:.3f} {WORLD_SIZE/2:.3f} 0.15" extent="{WORLD_SIZE/2:.3f}"/>',
    text,
    count=1,
)

OUT.write_text(text)
print(f"[OK] wrote {OUT}")
print(f"GRID_SIZE={GRID_SIZE}, zones={GRID_SIZE*GRID_SIZE}, robots={ROBOT_GRID*ROBOT_GRID}")
