import copy
import re
import os
import xml.etree.ElementTree as ET
from xml.dom import minidom


def _strip_whitespace(elem: ET.Element) -> None:
    elem.text = None
    elem.tail = None
    for child in elem:
        _strip_whitespace(child)


def parse_robot_from_node_id(node_id: str) -> str | None:
    m = re.search(r'_(R\d+)$', node_id)
    return m.group(1) if m else None


def build_parent_map(root: ET.Element) -> dict:
    parent_map = {}
    for parent in root.iter():
        for child in parent:
            parent_map[child] = parent
    return parent_map


def get_rs_robot(rs_elem: ET.Element) -> str | None:
    """
    ReactiveSequence의 직접 자식 RF들의 첫 번째 자식 node_id가
    모두 같은 _Ri로 끝나면 해당 robot_id 반환, 아니면 None.
    """
    child_rfs = [c for c in rs_elem if c.tag == 'ReactiveFallback']
    if not child_rfs:
        return None

    robots = set()
    for rf in child_rfs:
        children = list(rf)
        if not children:
            return None
        node_id = children[0].get('node_id', '')
        robot = parse_robot_from_node_id(node_id)
        if robot is None:
            return None
        robots.add(robot)

    return robots.pop() if len(robots) == 1 else None


def prune_block(block_rf: ET.Element, robot_id: str) -> ET.Element:
    """최상위 goal RF를 deep copy하되 다른 로봇의 expansion을 잘라낸다."""
    new_rf = ET.Element(block_rf.tag, block_rf.attrib)
    children = list(block_rf)
    new_rf.append(copy.deepcopy(children[0]))  # post-condition 리프
    if len(children) > 1:
        new_rf.append(_prune_rs(children[1], robot_id))
    return new_rf


def _prune_rs(rs: ET.Element, robot_id: str) -> ET.Element:
    new_rs = ET.Element(rs.tag, rs.attrib)
    for child in rs:
        if child.tag == 'ReactiveFallback':
            new_rs.append(_prune_rf(child, robot_id))
        else:
            new_rs.append(copy.deepcopy(child))
    return new_rs


def _prune_rf(rf: ET.Element, robot_id: str) -> ET.Element:
    post_cond = list(rf)[0]
    node_id = post_cond.get('node_id', '')
    if parse_robot_from_node_id(node_id) == robot_id:
        # Ri 소유 → expansion 유지, 내부 RS 재귀
        new_rf = ET.Element(rf.tag, rf.attrib)
        new_rf.append(copy.deepcopy(post_cond))
        if len(rf) > 1:
            new_rf.append(_prune_rs(list(rf)[1], robot_id))
        return new_rf
    else:
        # 다른 로봇 (또는 로봇 없음) → post-condition 리프만 반환
        return copy.deepcopy(post_cond)


def _collect_candidates(elem: ET.Element, robot_id: str, parent_map: dict, candidates: list):
    if elem.tag == 'ReactiveSequence':
        if get_rs_robot(elem) == robot_id:
            parent = parent_map.get(elem)
            if parent is not None and parent.tag == 'ReactiveFallback':
                candidates.append(parent)
    for child in elem:
        _collect_candidates(child, robot_id, parent_map, candidates)


def _is_descendant(elem: ET.Element, ancestor: ET.Element) -> bool:
    for child in ancestor.iter():
        if child is elem:
            return True
    return False


def collect_blocks(root: ET.Element, robot_id: str, parent_map: dict) -> list:
    # 1. 후보 수집 (원본 참조)
    candidates = []
    _collect_candidates(root, robot_id, parent_map, candidates)

    # 2. 중복 제거
    seen = set()
    unique = []
    for c in candidates:
        if id(c) not in seen:
            seen.add(id(c))
            unique.append(c)

    # 3. ancestor 필터링 (원본 참조 기준)
    survivors = [
        c for c in unique
        if not any(c is not other and _is_descendant(c, other) for other in unique)
    ]

    # 4. pruned deep copy 생성 후 반환
    result = []
    for block in survivors:
        pruned = prune_block(block, robot_id)
        _strip_whitespace(pruned)
        result.append(pruned)
    return result


def build_instance_bt(robot_id: str, blocks: list) -> ET.Element:
    if not blocks:
        root = ET.Element('AlwaysSuccess')
        return root

    if len(blocks) == 1:
        return blocks[0]

    root = ET.Element('Sequence')
    for block in blocks:
        root.append(block)
    return root


def save_instance_bt(robot_id: str, root_elem: ET.Element, output_dir: str) -> None:
    os.makedirs(output_dir, exist_ok=True)

    bt_root = ET.Element('root', {'BTCPP_format': '4'})
    bt = ET.SubElement(bt_root, 'BehaviorTree', {'ID': f'instance_bt_{robot_id}'})
    bt.append(root_elem)

    raw = ET.tostring(bt_root, encoding='unicode')
    pretty = minidom.parseString(raw).toprettyxml(indent='  ')
    lines = pretty.split('\n')
    if lines[0].startswith('<?xml'):
        lines[0] = '<?xml version="1.0" ?>'
    pretty = '\n'.join(lines)

    path = os.path.join(output_dir, f'instance_bt_{robot_id}.xml')
    with open(path, 'w', encoding='utf-8') as f:
        f.write(pretty)
    print(f'[extractor] saved: {path}')


def find_latest_globalbt(results_dir: str) -> str:
    """results/ 폴더에서 가장 최근 세션의 globalbt.xml 경로 반환."""
    if not os.path.isdir(results_dir):
        raise FileNotFoundError(f'results directory not found: {results_dir}')

    candidates = []
    for date_dir in os.listdir(results_dir):
        date_path = os.path.join(results_dir, date_dir)
        if not os.path.isdir(date_path):
            continue
        for session_dir in os.listdir(date_path):
            session_path = os.path.join(date_path, session_dir)
            xml_path = os.path.join(session_path, 'globalbt.xml')
            if os.path.isfile(xml_path):
                candidates.append(xml_path)

    if not candidates:
        raise FileNotFoundError(f'no globalbt.xml found under: {results_dir}')

    return sorted(candidates)[-1]


def generate_all(xml_path: str, total_robots: int = 9) -> None:
    if not os.path.exists(xml_path):
        raise FileNotFoundError(f'globalbt.xml not found: {xml_path}')

    tree = ET.parse(xml_path)
    xml_root = tree.getroot()

    bt_elem = xml_root.find('.//BehaviorTree')
    if bt_elem is None:
        raise ValueError('BehaviorTree element not found in globalbt.xml')

    bt_root_node = list(bt_elem)[0]  # 최상위 ReactiveFallback
    parent_map = build_parent_map(bt_root_node)

    output_dir = os.path.join(os.path.dirname(xml_path), 'instance_bt')

    for i in range(total_robots):
        robot_id = f'R{i}'
        blocks = collect_blocks(bt_root_node, robot_id, parent_map)
        root_elem = build_instance_bt(robot_id, blocks)
        save_instance_bt(robot_id, root_elem, output_dir)
        print(f'[extractor] {robot_id}: {len(blocks)} block(s)')


if __name__ == '__main__':
    import sys

    if len(sys.argv) >= 2:
        xml_path = sys.argv[1]
    else:
        script_dir = os.path.dirname(os.path.abspath(__file__))
        project_root = os.path.dirname(script_dir)
        results_dir = os.path.join(project_root, 'scenarios', 'robot_grid', 'results')
        xml_path = find_latest_globalbt(results_dir)
        print(f'[extractor] auto-detected: {xml_path}')

    generate_all(xml_path)
