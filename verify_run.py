"""Offline audit of the first full sequence from a Gazebo ROS launch log."""
import re
import sys
from pathlib import Path


def check(lines):
    shots = total = 0
    hits = []
    stages = ('fixed','random_fixed','small','big')
    index = 0
    for line in lines:
        if '发射指令已发送 #' in line:
            shots += 1
        hit = re.search(r'有效命中: target=(\d+) \+(\d+) 分 .*累计 (\d+) 分',line)
        if hit:
            target,value,score = map(int,hit.groups())
            if value != 30+10*index or score != total+value or target in hits:
                raise ValueError('unexpected score or duplicate target: '+line)
            total = score
            hits.append(target)
        if '阶段/轮完成!' in line:
            if sorted(hits)!=list(range(5)) or 'auto_advanced=True' not in line:
                raise ValueError('stage incomplete')
            print(stages[index],hits, 'total',total,'requests',shots)
            hits.clear()
            index += 1
            if index==4:
                return shots,total
    raise ValueError('fewer than four completed stages')


if __name__=='__main__':
    print('requests, score:',check(Path(sys.argv[1]).read_text().splitlines()))
