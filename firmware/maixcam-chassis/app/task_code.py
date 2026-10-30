# -*- coding: utf-8 -*-
"""任务码 A+B+C+D：桥侧唯一解析/校验与物料去向推导。

命题依据（2026 智能搬运，PDF 第 5–8 页）：
  A = 第一批三件颜色及搬运顺序；
  B = 第一批在粗加工区和暂存区的环号（两区共用）；
  C = 第二批三件颜色及搬运顺序；
  D = 第二批在粗加工区的环号。
第二批暂存没有独立环号：必须按颜色叠到第一批同色件的暂存环上。

本模块只做任务数据，不发命令、不碰坐标。二维码识别当前未实现；未来识别结果
通过桥 POST /task_code 调用这里的 parse()，赛时 /run 消费同一对象。
"""
from dataclasses import dataclass

COLOR_NAMES = {
    1: "红", 2: "黄", 3: "蓝", 4: "绿", 5: "黑", 6: "浅蓝",
}
COLOR_KEYS = {
    1: "red", 2: "yellow", 3: "blue", 4: "green", 5: "black", 6: "lightblue",
}


class TaskCodeError(ValueError):
    """任务码非法。入口必须先于任何运动拒绝。"""


def _group(token, name):
    if len(token) != 3 or not token.isdigit():
        raise TaskCodeError("%s 必须是三位数字：%r" % (name, token))
    return tuple(int(ch) for ch in token)


def _permutation(vals, name):
    if sorted(vals) != [1, 2, 3]:
        raise TaskCodeError("%s 必须是 1..3 的排列：%r" % (name, vals))


@dataclass(frozen=True)
class TaskCode:
    text: str
    colors: tuple
    rings: tuple

    @classmethod
    def parse(cls, text):
        if not isinstance(text, str):
            raise TaskCodeError("任务码必须是字符串")
        norm = text.strip().replace(" ", "")
        parts = norm.split("+")
        if len(parts) != 4:
            raise TaskCodeError("任务码必须为 A+B+C+D 四组：%r" % text)
        a = _group(parts[0], "A")
        b = _group(parts[1], "B")
        c = _group(parts[2], "C")
        d = _group(parts[3], "D")
        for vals, name in ((a, "A"), (c, "C")):
            if any(v < 1 or v > 6 for v in vals):
                raise TaskCodeError("%s 颜色码必须在 1..6：%r" % (name, vals))
            if len(set(vals)) != 3:
                raise TaskCodeError("%s 必须是三种不同颜色：%r" % (name, vals))
        if sorted(a) != sorted(c):
            raise TaskCodeError("A/C 必须是同一组三种颜色（每色两件，第二批同色码垛）：%r vs %r"
                                % (a, c))
        _permutation(b, "B")
        _permutation(d, "D")
        return cls(norm, (a, c), (b, d))

    def raw_picks(self, batch):
        """原料区三件：按颜色顺序，分别装到车载槽 1/2/3。"""
        return [{"slot": i + 1, "color": int(color)}
                for i, color in enumerate(self.colors[batch])]

    def rough_place(self, batch):
        """粗加工区：按任务颜色顺序把槽 i+1 放到 B/D[i]。"""
        ring_order = tuple(int(x) for x in self.rings[batch])
        ring_for_slot = [0, 0, 0]
        for i, ring in enumerate(ring_order):
            ring_for_slot[ring - 1] = i + 1
        return {"ring_order": ring_order, "ring_for_slot": tuple(ring_for_slot), "level": 0}

    def rough_pick(self, batch):
        """粗加工区回取：按同序从 B/D[i] 取回车载槽 i+1。"""
        return [{"ring": int(self.rings[batch][i]), "slot": i + 1}
                for i in range(3)]

    def temp_place(self, batch):
        """暂存区：第一批用 B；第二批找第一批同色件所在 B 环，层=1。"""
        if batch == 0:
            plan = self.rough_place(0)
            return {"ring_order": plan["ring_order"],
                    "ring_for_slot": plan["ring_for_slot"], "level": 0}
        first_colors = self.colors[0]
        first_rings = self.rings[0]
        second_colors = self.colors[1]
        order = []
        for color in second_colors:
            k = first_colors.index(color)
            order.append(int(first_rings[k]))
        ring_for_slot = [0, 0, 0]
        for i, ring in enumerate(order):
            ring_for_slot[ring - 1] = i + 1
        return {"ring_order": tuple(order), "ring_for_slot": tuple(ring_for_slot), "level": 1}

    def display(self):
        return "任务码 %s" % self.text

    def as_dict(self):
        return {
            "text": self.text,
            "colors": [[int(x) for x in g] for g in self.colors],
            "rings": [[int(x) for x in g] for g in self.rings],
            "color_names": [COLOR_NAMES[int(x)] for x in self.colors[0]],
            "batches": [
                {"colors": self.raw_picks(0), "rough": self.rough_place(0),
                 "temp": self.temp_place(0)},
                {"colors": self.raw_picks(1), "rough": self.rough_place(1),
                 "temp": self.temp_place(1)},
            ],
        }
