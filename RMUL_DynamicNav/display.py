from geometry_msgs.msg import Point
from visualization_msgs.msg import Marker, MarkerArray

class Display:
    def draw_map(self, grid):
        # VirtualBox 中 RViz 的索引纹理可能无法链接。将同行同色格合并为矩形，
        # 仅地图变化时重绘。数据直接取自规划器发布的 OccupancyGrid。
        if grid.data == self.last_grid:
            return
        self.last_grid = grid.data
        layers = {}
        for value, color in [(0, (.86, .90, .92)), (20, (.65, .78, .84)),
                             (50, (.47, .56, .62)), (100, (.09, .15, .21))]:
            m = Marker()
            m.header = grid.header
            m.ns, m.id, m.type = 'rmul', value, Marker.TRIANGLE_LIST
            m.scale.x = m.scale.y = m.scale.z = 1.
            m.pose.orientation.w = 1.
            m.color.r, m.color.g, m.color.b = color
            m.color.a = 1.
            layers[value] = m
        cols, step = grid.info.width, grid.info.resolution
        for y in range(grid.info.height):
            row = grid.data[y*cols:(y+1)*cols]
            x = 0
            while x < cols:
                value = row[x]
                end = x + 1
                while end < cols and row[end] == value:
                    end += 1
                if value in layers:
                    a, b, c, d = [Point(x=i*step, y=j*step) for i, j in
                                  [(x,y), (end,y), (end,y+1), (x,y+1)]]
                    layers[value].points.extend([a,b,c,a,c,d])
                x = end
        for layer in layers.values():
            if not layer.points:
                layer.action = Marker.DELETE
        self.map_view.publish(MarkerArray(markers=list(layers.values())))
