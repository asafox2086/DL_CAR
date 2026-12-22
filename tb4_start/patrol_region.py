"""Patrol bounds and a connected preview over known free map cells."""

import math

import numpy as np

from patrol_frontier import NEIGHBORS, distances, footprint_free


def cell_coordinates(point, meta):
    ox, oy, yaw = meta['origin']
    x, y = point[0] - ox, point[1] - oy
    c, s = math.cos(yaw), math.sin(yaw)
    return (c*x+s*y)/meta['res'], (-s*x+c*y)/meta['res']


def world_coordinates(column, row, meta):
    ox, oy, yaw = meta['origin']
    x, y = column*meta['res'], row*meta['res']
    c, s = math.cos(yaw), math.sin(yaw)
    return [float(ox+c*x-s*y), float(oy+s*x+c*y)]


def region_cells(grid, meta, region, inset=0.):
    if region['map_id'] != meta['id']:
        raise ValueError('所选范围属于另一张地图，请重新选择。')
    corners = np.array([cell_coordinates(point, meta) for point in region['corners']])
    left, bottom = corners.min(axis=0)
    right, top = corners.max(axis=0)
    rows, columns = np.ogrid[:grid.shape[0], :grid.shape[1]]
    return ((columns+.5 >= left+inset) & (columns+.5 <= right-inset) &
            (rows+.5 >= bottom+inset) & (rows+.5 <= top-inset))


def safe_cells(grid, meta, region):
    """Apply the selected bounds before inflating walls and unknown cells."""
    inside = region_cells(grid,meta,region,inset=.5)
    return footprint_free(inside & (grid >= 0) & (grid <= 20), .22, meta['res'])


def rectangle(corners, meta, label, minimum):
    if not isinstance(corners, list) or len(corners) != 2 or any(not isinstance(p, list) or len(p) != 2 for p in corners):
        raise ValueError(f'请选择{label}的两个对角。')
    if any(type(v) not in (int,float) or not math.isfinite(v) for p in corners for v in p):
        raise ValueError(f'{label}坐标无效。')
    a,b = (cell_coordinates(point,meta) for point in corners)
    left,right = sorted((a[0],b[0]))
    bottom,top = sorted((a[1],b[1]))
    if not 0 <= left < right <= meta['width'] or not 0 <= bottom < top <= meta['height']:
        raise ValueError('请把两个对角选在地图内。')
    if min(right-left,top-bottom)*meta['res'] < minimum:
        raise ValueError('范围太窄，请把两个对角拉开一些。')
    return {'map_id':meta['id'], 'corners':[world_coordinates(x,y,meta) for x,y in
            ((left,bottom),(right,bottom),(right,top),(left,top))],
            'area_m2':round((right-left)*(top-bottom)*meta['res']**2,2)}


def new_region(corners, meta, grid):
    region = rectangle(corners,meta,'巡逻范围',.55)
    walkable = safe_cells(grid,meta,region)
    if not walkable.any():
        raise ValueError('范围内没有足够的已知空地，请重新选择。')
    return region,route_preview(walkable,meta)


def new_dropoff_zone(corners, meta, grid):
    zone = rectangle(corners,meta,'投放区',meta['res'])
    cells = np.argwhere(region_cells(grid,meta,zone) & (grid >= 0) & (grid <= 25))
    if not len(cells):
        raise ValueError('投放区内没有已知空地，请重新选择。')
    center = np.mean([cell_coordinates(p,meta)[::-1] for p in zone['corners']],axis=0)
    row,col = cells[np.argmin(np.sum((cells+.5-center)**2,axis=1))]
    zone['point'] = world_coordinates(col+.5,row+.5,meta)
    return zone


def clear_segment(walkable, start, target):
    """Check every grid cell touched by a straight segment."""
    row,col = start
    dy,dx = target[0]-row,target[1]-col
    sy,sx = (1 if dy>0 else -1),(1 if dx>0 else -1)
    ny,nx = abs(dy),abs(dx)
    iy = ix = 0
    while ix < nx or iy < ny:
        a,b = (1+2*ix)*ny,(1+2*iy)*nx
        if a == b:
            if not (walkable[row,col+sx] and walkable[row+sy,col]):
                return False
            row += sy
            col += sx
            iy += 1
            ix += 1
        elif a < b:
            col += sx
            ix += 1
        else:
            row += sy
            iy += 1
        if not walkable[row,col]:
            return False
    return True


def connected_path(depth, current, target):
    path = [target]
    while path[-1] != current:
        r,c = path[-1]
        path.append(next((r+dr,c+dc) for dr,dc in NEIGHBORS
                         if 0<=r+dr<depth.shape[0] and 0<=c+dc<depth.shape[1]
                         and depth[r+dr,c+dc] == depth[r,c]-1))
    return list(reversed(path))


def simplify_path(walkable, path):
    corners = [path[0]]
    for previous, cell, following in zip(path,path[1:],path[2:]):
        if (cell[0]-previous[0],cell[1]-previous[1]) != (following[0]-cell[0],following[1]-cell[1]):
            corners.append(cell)
    corners.append(path[-1])
    line = [corners[0]]
    index = 0
    while index < len(corners)-1:
        target = next(i for i in range(len(corners)-1,index,-1) if clear_segment(walkable,corners[index],corners[i]))
        line.append(corners[target])
        index = target
    return line


def route_preview(walkable, meta, start=None, limit=8):
    """Find reachable observation stops and paths that stay in the patrol mask."""
    cells = np.argwhere(walkable)
    if not len(cells):
        return {'line':[], 'stops':[]}
    if start is None:
        center = (cells.min(axis=0)+cells.max(axis=0))/2
        current = tuple(cells[np.argmin(np.sum((cells-center)**2,axis=1))])
    else:
        x,y = cell_coordinates(start,meta)
        current = (math.floor(y),math.floor(x))
        if not (0 <= current[0] < walkable.shape[0] and 0 <= current[1] < walkable.shape[1]
                and walkable[current]):
            raise ValueError('小车需要停在巡逻范围内的可通行空地。')
    start_cell = current
    first_depth,_ = distances(walkable,[start_cell])
    reachable = first_depth[tuple(cells.T)] > 0
    observation_cells = []
    min_distance = (.42/meta['res'])**2
    spacing = np.sum((cells-np.array(current))**2,axis=1)
    for _ in range(limit-1):
        candidates = np.flatnonzero(reachable & (spacing>=min_distance))
        if not len(candidates):
            break
        target = tuple(cells[candidates[np.argmax(spacing[candidates])]])
        observation_cells.append(target)
        spacing = np.minimum(spacing,np.sum((cells-np.array(target))**2,axis=1))
    stops = [start_cell]
    route = [start_cell]
    depth = first_depth
    while observation_cells:
        target = min(observation_cells,key=lambda cell:depth[cell])
        observation_cells.remove(target)
        route.extend(simplify_path(walkable,connected_path(depth,current,target))[1:])
        stops.append(target)
        current = target
        if observation_cells:
            depth,_ = distances(walkable,[current])
    return {name:[world_coordinates(c+.5,r+.5,meta) for r,c in points]
            for name,points in (('line',route),('stops',stops))}


def route_from_location(grid, meta, region, start):
    walkable = safe_cells(grid,meta,region)
    x,y = cell_coordinates(start,meta)
    cell = (math.floor(y),math.floor(x))
    if not (0<=cell[0]<grid.shape[0] and 0<=cell[1]<grid.shape[1]):
        raise ValueError('当前位置在已保存地图之外。')
    if walkable[cell]:
        return route_preview(walkable,meta,start=start)
    known_floor = footprint_free((grid>=0)&(grid<=20),.22,meta['res'])
    if not known_floor[cell]:
        raise ValueError('当前位置附近没有足够的已知空地供小车行驶。')
    depth,_ = distances(known_floor,[cell])
    targets = np.argwhere(walkable & (depth>0))
    if not len(targets):
        raise ValueError('当前位置到巡逻区之间没有找到可通行路线。')
    entry = tuple(targets[np.argmin(depth[tuple(targets.T)])])
    entrance = world_coordinates(entry[1]+.5,entry[0]+.5,meta)
    route = route_preview(walkable,meta,start=entrance)
    route['entry_line'] = [world_coordinates(c+.5,r+.5,meta)
                           for r,c in simplify_path(known_floor,connected_path(depth,cell,entry))]
    return route
