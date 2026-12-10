"""给真实 T01 节点提供原始 PCD；旧 PA001 的 map.bin 夹具仍由调用者保留。"""
def write_pcd(path, points):
    points = list(points)
    path.write_text('VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n'
                    f'WIDTH {len(points)}\nHEIGHT 1\nPOINTS {len(points)}\nDATA ascii\n'
                    + ''.join(f'{x} {y} {z}\n' for x, y, z in points))
