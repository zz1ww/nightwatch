# zones.yaml 文本读写辅助（只依赖标准库，方便单测与复用）
# 负责人：P6 / P1

import re


def format_room_line(room_id, x, y, yaw):
    """生成 rooms 列表里的一行（与现有 zones.yaml 风格一致）。"""
    return '  - {id: "%s", door: [%.3f, %.3f], yaw: %.4f}' % (
        str(room_id), float(x), float(y), float(yaw))


def _find_rooms_block(lines):
    for i, line in enumerate(lines):
        if line.strip() == 'rooms:' and not line.startswith((' ', '\t')):
            return i
    return None


def upsert_room_text(text, room_id, x, y, yaw):
    """在 zones.yaml 文本中新增/更新一个房间；保留其余内容与注释。

    返回 (新文本, 是否新增)。只按一行的 `- {id: ..., door: [...], yaw: ...}`
    形式匹配已存在的房间；找不到时按“新增”追加到 rooms 段末尾。
    """
    lines = text.splitlines()
    entry = format_room_line(room_id, x, y, yaw)
    start = _find_rooms_block(lines)

    if start is None:
        if lines and lines[-1].strip():
            lines.append('')
        lines.append('rooms:')
        lines.append(entry)
        return '\n'.join(lines) + '\n', True

    # 找到 rooms 段结束（下一个顶格的非注释、非空行）
    end = start + 1
    last_entry = None
    rid = re.escape(str(room_id))
    pattern = re.compile(
        r'^\s*-\s*\{.*\bid:\s*["\']?' + rid + r'["\']?\s*[,}].*\}\s*$')
    while end < len(lines):
        line = lines[end]
        stripped = line.strip()
        if stripped == '' or stripped.startswith('#'):
            end += 1
            continue
        if not line.startswith((' ', '\t', '-')):
            break
        if stripped.startswith('-'):
            last_entry = end
            if pattern.match(line):
                lines[end] = entry
                return '\n'.join(lines) + '\n', False
        end += 1

    insert_at = (last_entry + 1) if last_entry is not None else (start + 1)
    lines.insert(insert_at, entry)
    return '\n'.join(lines) + '\n', True
