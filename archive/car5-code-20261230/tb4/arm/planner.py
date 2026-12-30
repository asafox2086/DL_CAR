"""Axis-by-axis home planning. No servo I/O; a commissioned collision checker is required.
Every edge, including an apparently direct return, is checked through its interior.
"""
import itertools
import math
import random
import time

class PlanningError(RuntimeError):
    pass

def plan(start, goal, bounds, valid, *, resolution=8, stride=96,
         seconds=5.0, iterations=4000, seed=27):
    """Return configurations connected by single-axis, collision-checked edges.
    Units are encoder ticks. No angular wrapping and no exemption of start state.
    `valid` must include the actual arm, base, mounted sensors and environment.
    """
    start,goal=tuple(start),tuple(goal)
    bounds=tuple(tuple(b) for b in bounds)
    dimensions=len(start)
    deadline=time.monotonic()+seconds
    cache={}
    def check(q):
        q=tuple(q)
        if any(not lo<=x<=hi for x,(lo,hi) in zip(q,bounds)):
            return False
        if q not in cache:
            result=valid(q)  # Exceptions are failures, never presumed free space.
            cache[q]=bool(result)
        return cache[q]
    def edge(a,b):
        if sum(x!=y for x,y in zip(a,b))>1:
            return False
        count=max(1,math.ceil(max(abs(x-y) for x,y in zip(a,b))/resolution))
        for index in range(count+1):
            if not check(tuple(x+(y-x)*index/count for x,y in zip(a,b))):
                return False
        return True
    if start==goal:
        return [start]
    # A clear axis order is cheaper than a sampling search. Try a bounded subset.
    for order in itertools.islice(itertools.permutations(range(dimensions)),12):
        route=[start]
        for axis in order:
            candidate=list(route[-1]);candidate[axis]=goal[axis];candidate=tuple(candidate)
            if not edge(route[-1],candidate):
                break
            if candidate!=route[-1]:route.append(candidate)
        else:
            return route
    randomizer=random.Random(seed)
    nodes=[start];parents=[None]
    scales=[hi-lo for lo,hi in bounds]
    for _ in range(iterations):
        if time.monotonic()>deadline:break
        sample=goal if randomizer.random()<.3 else tuple(randomizer.uniform(lo,hi) for lo,hi in bounds)
        index=min(range(len(nodes)),key=lambda k:sum(((x-y)/s)**2 for x,y,s in zip(nodes[k],sample,scales)))
        origin=nodes[index]
        axes=list(range(dimensions));randomizer.shuffle(axes)
        axis=max(axes,key=lambda j:abs(sample[j]-origin[j])/scales[j])
        candidate=list(origin)
        candidate[axis]=max(bounds[axis][0],min(bounds[axis][1],round(origin[axis]+max(-stride,min(stride,sample[axis]-origin[axis])))))
        candidate=tuple(candidate)
        if candidate==origin or candidate in nodes or not edge(origin,candidate):continue
        nodes.append(candidate);parents.append(index)
        route=[candidate]
        order=sorted(range(dimensions),key=lambda j:abs(candidate[j]-goal[j])/scales[j],reverse=True)
        for j in order:
            endpoint=list(route[-1]);endpoint[j]=goal[j];endpoint=tuple(endpoint)
            if not edge(route[-1],endpoint):break
            if endpoint!=route[-1]:route.append(endpoint)
        else:
            prefix=[];cursor=len(nodes)-1
            while cursor is not None:
                prefix.append(nodes[cursor]);cursor=parents[cursor]
            return list(reversed(prefix))+route[1:]
    return [start]


def steps(route, motor_ids):
    result=[]
    for a,b in zip(route,route[1:]):
        changed=[j for j,(x,y) in enumerate(zip(a,b)) if x!=y]
        for j in changed:
            result.append([motor_ids[j],int(round(b[j]))])
    return result
