"""Kinematic bending trial on the actual Camry rear cushion base shell.

Usage: python audit_cushion_bending.py CAMRY_KEY [--lift 1 3 5 10]
The trial holds one front datum and translates the other vertically by the
requested mm. It integrates the elastic membrane and bending energy of one
smooth assumed displacement field on the original 2 mm base. The local shape
assumption, absent foam/fixture loads and clip law make this a source-based
screening experiment, not an insertion-force or installed-clip simulation.
Requires numpy. Coordinates and energy are in mm and N mm.
"""
import argparse
import json
from pathlib import Path
import numpy as np


def source_mesh(path):
    faces, nodes, part, section, material = [], {}, None, None, None
    sets, wanted_sets = {}, (2200101, 2200102)
    with path.open(encoding="utf8") as stream:
        for line in stream:
            if line.startswith("*"):
                kind, index = line.strip(), 0
                continue
            if line.startswith("$") or not line.strip():
                continue
            if kind == "*PART" and index == 1 and int(line[:10]) == 2000980:
                part = (int(line[10:20]), int(line[20:30]))
            elif kind == "*SECTION_SHELL":
                if index == 0:
                    sid = int(line[:10])
                elif index == 1 and sid == 2000980:
                    section = float(line[:10])
            elif kind == "*MAT_PIECEWISE_LINEAR_PLASTICITY" and index == 0 and int(line[:10]) == 2000980:
                material = tuple(float(line[i:i+10]) for i in (20,30,40))
            elif kind == "*SET_NODE_LIST":
                if index == 0:
                    sid = int(line[:10])
                elif sid in wanted_sets:
                    ids = [n for n in map(int, line.split()) if n]
                    sets.setdefault(sid, []).extend(ids)
                    nodes.update(dict.fromkeys(ids))
            elif kind == "*ELEMENT_SHELL" and int(line[8:16]) == 2000980:
                ids = list(dict.fromkeys(map(int, line[16:48].split())))
                faces.append(ids[:3])
                if len(ids) == 4:
                    faces.append([ids[0],ids[2],ids[3]])
                nodes.update(dict.fromkeys(ids))
            elif kind == "*NODE":
                nid = int(line[:8])
                if nid in nodes:
                    nodes[nid] = [float(line[8:24]), -float(line[24:40]), float(line[40:56])]
            index += 1
    if part != (2000980,2000980) or None in (section, material):
        raise ValueError("Unexpected seat base material or section")
    tr = np.asarray([[nodes[n] for n in t] for t in faces])
    datums = np.asarray([np.mean([nodes[n] for n in sets[s]],axis=0) for s in wanted_sets])
    return tr, datums, section, material


def dot(a, b):
    return np.einsum("ij,ij->i",a,b)


class ShellTrial:
    def __init__(self, triangles, datums, thickness, material):
        self.t = thickness
        self.E,self.nu,self.yield_stress = material
        self.anchors = datums
        self.center = triangles.mean(axis=1)
        u,v = triangles[:,1]-triangles[:,0],triangles[:,2]-triangles[:,0]
        n = np.cross(u,v)
        self.area = np.linalg.norm(n,axis=1)*.5
        self.x = u/np.linalg.norm(u,axis=1)[:,None]
        self.y = np.cross(n/(2.*self.area[:,None]),self.x)

    def test(self, lift, held_side, neutral_height):
        a,b = self.anchors[held_side,1],self.anchors[1-held_side,1]
        L = b-a
        u = np.clip((self.center[:,1]-a)/L,0.,1.)
        active = (u>0.) & (u<1.)
        # w/lift = 10u^3-15u^4+6u^5 between the two measured front hooks.
        v = 30*u**2*(1-u)**2*lift/L
        acc = 60*u*(1-u)*(1-2*u)*lift/L**2
        jerk = 60*(1-6*u+6*u*u)*active*lift/L**3
        theta = np.arctan(v)
        s,c = np.sin(theta),np.cos(theta)
        dtheta = acc/(1+v*v)
        ddtheta = jerk/(1+v*v)-2*v*acc**2/(1+v*v)**2
        z = self.center[:,2]-neutral_height
        yy = 1-z*c*dtheta
        zy = v-z*s*dtheta
        def tangent(e):
            return np.column_stack((e[:,0],yy*e[:,1]-s*e[:,2],zy*e[:,1]+c*e[:,2]))
        ax,ay = tangent(self.x),tangent(self.y)
        normal = np.cross(ax,ay)
        normal /= np.linalg.norm(normal,axis=1)[:,None]
        hyy = normal[:,1]*z*(s*dtheta**2-c*ddtheta)+normal[:,2]*(acc-z*(c*dtheta**2+s*ddtheta))
        hyz = -dtheta*(normal[:,1]*c+normal[:,2]*s)
        def curvature(e,f):
            return hyy*e[:,1]*f[:,1]+hyz*(e[:,1]*f[:,2]+e[:,2]*f[:,1])
        kx,ky,kxy = curvature(self.x,self.x),curvature(self.y,self.y),curvature(self.x,self.y)
        ex,ey,exy = (dot(ax,ax)-1)*.5,(dot(ay,ay)-1)*.5,dot(ax,ay)*.5
        def elastic(a,b,c):
            return a*a+b*b+2*self.nu*a*b+2*(1-self.nu)*c*c
        A = self.E*self.t/(1-self.nu**2)
        D = self.E*self.t**3/(12*(1-self.nu**2))
        membrane = float((self.area*elastic(ex,ey,exy)).sum()*.5*A)
        bending = float((self.area*elastic(kx,ky,kxy)).sum()*.5*D)
        max_mpa = 0.
        for zeta in (-self.t*.5,self.t*.5):
            a,b,c = ex-zeta*kx,ey-zeta*ky,exy-zeta*kxy
            sx,sy = self.E/(1-self.nu**2)*(a+self.nu*b),self.E/(1-self.nu**2)*(b+self.nu*a)
            tau = self.E*c/(1+self.nu)
            max_mpa=max(max_mpa,float(np.sqrt(sx*sx-sx*sy+sy*sy+3*tau*tau).max()))
        return membrane,bending,max_mpa

    def result(self, lift, held_side):
        # Both endpoints remain fixed to their specified positions for any
        # neutral height. Choose it by minimizing total base strain energy.
        lo,hi = self.center[:,2].min(),self.center[:,2].max()
        def energy(height,load):
            m,b,_ = self.test(load,held_side,height)
            return m+b
        for _ in range(20):
            q,r=(2*lo+hi)/3,(lo+2*hi)/3
            if energy(q,lift)<energy(r,lift):
                hi=r
            else:
                lo=q
        neutral=float((lo+hi)*.5)
        membrane,bending,stress=self.test(lift,held_side,neutral)
        delta=.005
        reaction=(energy(neutral,lift+delta)-energy(neutral,lift-delta))/(2*delta)
        return {"opposite_datum_lift_mm":lift,"trial_reaction_N":reaction,
                "membrane_energy_N_mm":membrane,"bending_energy_N_mm":bending,
                "neutral_height_mm":neutral,"max_linear_elastic_vm_MPa":stress,
                "within_source_nominal_yield":stress<self.yield_stress}


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("key",type=Path)
    p.add_argument("--lift",nargs="+",type=float,default=[1.,3.,5.,10.])
    args=p.parse_args()
    shell=ShellTrial(*source_mesh(args.key))
    out={side:[shell.result(lift,idx) for lift in args.lift] for idx,side in enumerate(("left_held","right_held"))}
    print(json.dumps(out,indent=2))
