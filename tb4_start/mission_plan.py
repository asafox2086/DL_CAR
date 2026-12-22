"""Patrol and delivery planning on a live occupancy grid, with no ROS writes."""
import math

import numpy as np

from patrol_frontier import choose_frontier, distances, footprint_free
from patrol_region import cell_coordinates, clear_segment, connected_path, world_coordinates

BODY_CLEARANCE = .26
LANDING_MARGIN = .12


def inside(rect, point, margin=0.):
    return all(lo+margin <= value <= hi-margin
               for lo,hi,value in zip(rect[:2],rect[2:],point[:2]))


def rectangle(values):
    if len(values)!=4 or not all(math.isfinite(v) and abs(v)<100 for v in values):
        raise ValueError('请输入地图上的两个角点，单位米')
    a,b,c,d=values
    bounds=min(a,c),min(b,d),max(a,c),max(b,d)
    if not all(.80<=span<=8. for span in (bounds[2]-bounds[0],bounds[3]-bounds[1])):
        raise ValueError('区域的长宽需在 0.8 至 8 米之间')
    return bounds


def local_to_world(pose, point):
    x,y,yaw=pose
    c,s=math.cos(yaw),math.sin(yaw)
    a,b=point[:2]
    return x+c*a-s*b,y+s*a+c*b


def world_to_local(pose, point):
    x,y,yaw=pose
    c,s=math.cos(yaw),math.sin(yaw)
    a,b=point[0]-x,point[1]-y
    return c*a+s*b,-s*a+c*b


class Grid:
    def __init__(self,cells,meta,area):
        self.cells,self.meta,self.area=cells,meta,area
        ox,oy,yaw=meta['origin']
        rows,cols=np.ogrid[:cells.shape[0],:cells.shape[1]]
        cols,rows=(cols+.5)*meta['res'],(rows+.5)*meta['res']
        c,s=math.cos(yaw),math.sin(yaw)
        x,y=ox+c*cols-s*rows,oy+s*cols+c*rows
        a,b,d,e=area
        self.allowed=(a<=x)&(x<=d)&(b<=y)&(y<=e)
        self.free=(cells>=0)&(cells<=20)&self.allowed
        self.floor=footprint_free(self.free,BODY_CLEARANCE,meta['res'])
        self.landing=footprint_free(self.free,LANDING_MARGIN,meta['res'])

    def cell(self,point):
        col,row=cell_coordinates(point,self.meta)
        return math.floor(row),math.floor(col)

    def center(self,cell):
        row,col=cell
        return world_coordinates(col+.5,row+.5,self.meta)

    @staticmethod
    def contains(mask,cell):
        row,col=cell
        return 0<=row<mask.shape[0] and 0<=col<mask.shape[1] and bool(mask[row,col])

    def safe(self,point):
        return self.contains(self.floor,self.cell(point))

    def from_robot(self,pose):
        cell=self.cell(pose)
        if not self.contains(self.floor,cell):
            raise RuntimeError('当前车位缺少已知空闲地图或边界余量')
        return distances(self.floor,[cell])[0]

    def segment_safe(self,start,end):
        return self.safe(start) and self.safe(end) and clear_segment(self.floor,self.cell(start),self.cell(end))

    def next_waypoint(self,pose,target):
        start,end=self.cell(pose),self.cell(target)
        depth=self.from_robot(pose)
        if not self.contains(depth>=0,end):
            raise RuntimeError('实时地图中找不到通往目标的已知空闲路线')
        if start==end:
            return target
        path=connected_path(depth,start,end)
        for cell in reversed(path[1:]):
            point=self.center(cell)
            if math.dist(pose[:2],point)<=.25 and clear_segment(self.floor,start,cell):
                return point
        raise RuntimeError('找不到有足够安全余量的下一小段')

    def patrol_point(self,pose,visited):
        start=self.cell(pose)
        frontier=choose_frontier(self.cells,self.meta['res'],start,self.allowed,
                                 [self.cell(p) for p in visited],clearance=BODY_CLEARANCE)
        if frontier:
            return self.center((frontier.row,frontier.column))
        depth=self.from_robot(pose)
        cells=np.argwhere(depth>=math.ceil(.24/self.meta['res']))
        best=None
        for row,col in cells[::max(1,len(cells)//900)]:
            point=self.center((row,col))
            novelty=min(math.dist(point,prior) for prior in visited)
            score=novelty-.08*depth[row,col]*self.meta['res']
            if novelty>=.20 and (best is None or score>best[0]):
                best=score,point
        return best[1] if best else None

    def approach_point(self,pose,bottle):
        depth=self.from_robot(pose)
        bearing=math.atan2(pose[1]-bottle[1],pose[0]-bottle[0])
        options=[]
        for offset in (0.,-.28,.28,-.55,.55,-.85,.85):
            angle=bearing+offset
            for radius in (.50,.57,.63):
                point=bottle[0]+radius*math.cos(angle),bottle[1]+radius*math.sin(angle)
                row,col=self.cell(point)
                if self.contains(depth>=0,(row,col)):
                    options.append((depth[row,col]*self.meta['res']+abs(offset)*.3,point))
        if not options:
            raise RuntimeError('锁定的瓶子周边没有可达的停靠观察点')
        return min(options,key=lambda item:item[0])[1]

    def drop_point(self,pose,zone,release):
        depth=self.from_robot(pose)
        center=((zone[0]+zone[2])/2,(zone[1]+zone[3])/2)
        best=None
        for row,col in np.argwhere(depth>=0):
            point=self.center((row,col))
            if not inside(zone,point,.08):
                continue
            direction=math.atan2(center[1]-point[1],center[0]-point[0])-math.atan2(release[1],release[0])
            for offset in (0.,.26,-.26,.52,-.52):
                candidate=(*point,direction+offset)
                if self.drop_safe(candidate,zone,release):
                    score=depth[row,col]*self.meta['res']+math.dist(local_to_world(candidate,release),center)
                    if best is None or score<best[0]:
                        best=score,candidate
        if not best:
            raise RuntimeError('投放区没有可达的停车点和落点，请检查区域与地图')
        return best[1]

    def drop_safe(self,pose,zone,release):
        landing=local_to_world(pose,release)
        return (self.safe(pose) and inside(zone,pose,.04) and inside(zone,landing,LANDING_MARGIN)
                and self.contains(self.landing,self.cell(landing)))
