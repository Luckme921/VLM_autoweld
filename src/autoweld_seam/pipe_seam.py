#!/usr/bin/env python3
"""Offline extraction of visible pipe saddle segments from Mech-Eye XYZ PLY (mm)."""
import argparse
import csv
import hashlib
import itertools
import json
import os
from pathlib import Path
import uuid
from datetime import datetime

# Small 3x3 and 5x5 problems are faster with one BLAS thread.
os.environ["OPENBLAS_NUM_THREADS"] = "1"
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation


class InsufficientEvidence(ValueError):
    pass


def read_ply(path):
    with path.open("rb") as f:
        header = []
        for _ in range(256):
            line = f.readline().decode("ascii").strip()
            header.append(line)
            if line == "end_header":
                break
        props = [s.split()[-1] for s in header if s.startswith("property ")]
        elements = [s.split() for s in header if s.startswith("element ")]
        if (header[0] != "ply" or header[-1] != "end_header" or "format ascii 1.0" not in header
                or len(elements) != 1 or elements[0][1] != "vertex" or props != ["x", "y", "z"]):
            raise ValueError("expected raw SDK ASCII XYZ PLY in millimeters")
        points = np.loadtxt(f, dtype=np.float64, ndmin=2)
    if points.shape != (int(elements[0][2]), 3) or not np.isfinite(points).all():
        raise ValueError("incomplete or nonfinite ROI PLY")
    return points


def unit(v):
    return v / np.maximum(np.linalg.norm(v, axis=-1, keepdims=True), 1e-12)


def basis(axis):
    first = unit(np.cross(axis, np.eye(3)[np.argmin(np.abs(axis))]))
    return first, np.cross(axis, first)


def radial(points, model):
    center, axis, radius = model
    diff = points - center
    vec = diff - (diff @ axis)[:, None] * axis
    return np.linalg.norm(vec, axis=1) - radius, unit(vec)


def samples(points, voxel):
    # Integer voxel IDs give one representative per occupied volume.
    key = np.floor((points - points.min(axis=0)) / voxel).astype(np.int64)
    ids = np.ravel_multi_index(key.T, key.max(axis=0) + 1)
    _, indices = np.unique(ids, return_index=True)
    p = points[indices]
    if len(p) < 160:
        raise InsufficientEvidence("too few occupied voxels")
    near = p[cKDTree(p).query(p, k=16)[1]]
    delta = near - near.mean(axis=1, keepdims=True)
    values, vectors = np.linalg.eigh(delta.transpose(0, 2, 1) @ delta)
    n = vectors[:, :, 0]
    n *= np.where((n * p).sum(axis=1) > 0, -1, 1)[:, None]
    good = values[:, 0] < 0.15 * values[:, 1]
    return p[good], n[good]


def refine(p, model):
    center, axis, radius = model
    origin = p.mean(axis=0)
    center = center + axis * ((origin - center) @ axis)
    u, v = basis(axis)

    def unpack(x):
        return center + x[0]*u + x[1]*v, unit(axis + x[2]*u + x[3]*v), radius+x[4]

    def distances(x):
        c, a, r = unpack(x)
        return np.linalg.norm(np.cross(p-c, a), axis=1) - r

    fit = least_squares(distances, np.zeros(5), loss="soft_l1", f_scale=0.35, max_nfev=60)
    if not fit.success:
        raise InsufficientEvidence("cylinder refinement did not converge")
    return unpack(fit.x)


def segment(p, n, rng):
    if len(p) < 100:
        raise InsufficientEvidence("too few points on second pipe")
    idx = rng.choice(len(p), min(1500, len(p)), replace=False)
    sub, normals = p[idx], n[idx]
    best, model = 0, None
    extent = np.linalg.norm(np.ptp(p, axis=0))
    for i, j in rng.integers(len(p), size=(1600, 2)):
        a = np.cross(n[i], n[j])
        if np.linalg.norm(a) < 0.28:
            continue
        a = unit(a)
        dn = n[i]-n[j]
        r = ((p[i]-p[j]) @ dn) / (dn @ dn)
        if not 1 < r < extent:
            continue
        c = p[i]-r*n[i]
        d, normals_hat = radial(sub, (c, a, r))
        score = np.count_nonzero((abs(d)<1.2) & ((normals_hat*normals).sum(axis=1)>0.92))
        if score > best:
            best, model = score, (c, a, r)
    if best < max(18, 0.04*len(sub)):
        raise InsufficientEvidence("no supported convex cylinder")
    for tol in (1.8, 1.0, 0.8):
        d, nh = radial(p, model)
        use = p[(abs(d)<tol) & ((n*nh).sum(axis=1)>0.90)]
        if len(use)<80:
            raise InsufficientEvidence("too few cylinder inliers")
        model = refine(use[::max(1, len(use)//4000)], model)
    return model


def fit_pipes(p, n):
    rng = np.random.default_rng(42)
    first = segment(p, n, rng)
    d, nh = radial(p, first)
    rest = (abs(d)>1.5) | ((n*nh).sum(axis=1)<0.85)
    second = segment(p[rest], n[rest], rng)
    models = sorted([first, second], key=lambda m: -m[2])
    for i, (c, a, r) in enumerate(models):
        models[i] = (c, a if a[np.argmax(abs(a))]>0 else -a, r)
    return models


def supports(p, n, models):
    residuals, normals = zip(*(radial(p, m) for m in models))
    info, trees, inliers = [], [], []
    for i, (c, a, r) in enumerate(models):
        e = abs(residuals[i])
        keep = (e < 0.9) & ((n*normals[i]).sum(axis=1)>0.92) & (e+0.35 < abs(residuals[1-i]))
        if keep.sum()<100:
            raise InsufficientEvidence("insufficient distinct surface evidence")
        u, v = basis(a)
        angles = np.sort(np.arctan2(normals[i][keep]@u, normals[i][keep]@v))
        arc = 360 - np.degrees(np.diff(angles, append=angles[0]+2*np.pi).max())
        span = np.ptp((p[keep]-c) @ a)
        info.append(dict(diameter_mm=2*r, axis=a.tolist(), axis_point_mm=c.tolist(),
                         surface_voxels=int(keep.sum()), surface_rms_mm=np.sqrt(np.mean(e[keep]**2)),
                         angular_span_deg=arc, axial_span_mm=span))
        if arc<30 or span<10:
            raise InsufficientEvidence("insufficient observed cylinder arc/length")
        # A fillet between exterior pipe walls must be observed on each
        # wall on the outside of the other cylinder. Interior continuations
        # can otherwise support a false intersection of infinite surfaces.
        outer = keep & (residuals[1-i] > 0.35)
        if outer.sum()<3:
            raise InsufficientEvidence("no exterior support for a pipe")
        trees.append(cKDTree(p[outer]))
        inliers.append(p[keep])
    return info, trees, inliers


def intersection(models, theta, sign):
    (c,a,r), (b,v,s) = models
    u,w = basis(v)
    rim = b + s*(np.cos(theta)[:,None]*u + np.sin(theta)[:,None]*w)
    d = rim-c
    vp = v-(v@a)*a
    dp = d-(d@a)[:,None]*a
    k = vp@vp
    if k < np.sin(np.deg2rad(15))**2:
        raise InsufficientEvidence("near-parallel pipes outside V1 scope")
    t = dp@vp
    disc = t*t-k*((dp*dp).sum(axis=1)-r*r)
    z = (-t + sign*np.sqrt(np.maximum(disc, 0)))/k
    return rim + z[:,None]*v, disc>0


def runs(mask):
    # Unroll at a rejected bin so a visible arc crossing 0 degrees stays connected.
    start = int(np.flatnonzero(~mask)[0]) if not mask.all() else 0
    indices = np.roll(np.arange(len(mask)), -start)
    return [np.array(list(group)) for valid, group in itertools.groupby(indices, key=mask.__getitem__) if valid]


def extract(points):
    p,n = samples(points, 1.0)
    models = fit_pipes(p,n)
    info,trees,inliers = supports(p,n,models)
    angle = np.degrees(np.arccos(np.clip(abs(models[0][1]@models[1][1]),0,1)))
    # Spatial block jackknife: keep the seam parametrization fixed; estimate local
    # displacement of its intersection in the plane transverse to the tangent.
    variations = []
    for fold in range(4):
        alternative = []
        for pts, model in zip(inliers,models):
            tile = np.floor(pts / 12).astype(int)
            sub = pts[(tile @ [1,3,5])%4 != fold]
            if len(sub)<80:
                raise InsufficientEvidence("insufficient independent spatial blocks")
            alternative.append(refine(sub[::max(1,len(sub)//4000)], model))
        variations.append(alternative)
    theta = np.linspace(0,2*np.pi,max(120,int(np.ceil(2*np.pi*models[1][2]/0.6))),endpoint=False)
    paths, evidence = [], []
    for sign in (-1,1):
        q,valid = intersection(models,theta,sign)
        normals = [radial(q,m)[1] for m in models]
        cosine = (normals[0]*normals[1]).sum(axis=1)
        leverage = np.maximum(1e-8,1-cosine**2)
        spread = np.zeros(len(q))
        for pair in variations:
            e,f = (radial(q,m)[0] for m in pair)
            spread = np.maximum(spread,np.sqrt(np.maximum(0,e*e+f*f-2*cosine*e*f)/leverage))
        dist = np.column_stack([tree.query(q,k=3)[0][:,-1] for tree in trees])
        visible = valid & (dist.max(axis=1)<=4.0) & (spread<=0.6) & (leverage>0.10)
        retained = np.zeros(len(q),dtype=bool)
        for ids in runs(visible):
            if len(ids)<3:
                continue
            xyz = q[ids]
            arc = np.r_[0,np.cumsum(np.linalg.norm(np.diff(xyz,axis=0),axis=1))]
            if arc[-1]<8:
                continue
            retained[ids] = True
            # Keep points on the analytic curve, roughly 2 mm apart, including endpoints.
            take = np.unique(np.r_[0,np.searchsorted(arc,np.arange(2,arc[-1]-1,2)),len(ids)-1])
            x = unit(np.cross(normals[0][ids],normals[1][ids]))
            x *= np.where((x*np.gradient(xyz,axis=0)).sum(axis=1)<0,-1,1)[:,None]
            z = -unit(normals[0][ids]+normals[1][ids])
            y = unit(np.cross(z,x))
            frames = np.stack([x,y,unit(np.cross(x,y))],axis=2)
            paths.append((xyz[take],frames[take],dist[ids][take],spread[ids][take],arc[take],xyz))
        evidence.extend(zip(np.full(len(q),sign), np.degrees(theta), valid, dist[:,0], dist[:,1],
                            spread, visible, retained))
    return models,info,angle,paths,evidence


def colored_ply(path, points, colors):
    with path.open("xb") as f:
        f.write(("ply\nformat binary_little_endian 1.0\ncomment camera frame, units mm\n"
                 f"element vertex {len(points)}\nproperty float x\nproperty float y\nproperty float z\n"
                 "property uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n").encode())
        records = np.empty(len(points),dtype=[("xyz","<f4",3),("rgb","u1",3)])
        records["xyz"], records["rgb"] = points, colors
        records.tofile(f)


def write_outputs(out, points, models, paths):
    colors = np.full((len(points),3),140,dtype=np.uint8)
    all_q = np.vstack([path[-1] for path in paths]) if paths else np.empty((0,3))
    tree = cKDTree(all_q) if paths else None
    for start in range(0,len(points),100000):
        block = points[start:start+100000]
        rgb = colors[start:start+len(block)]
        e,f = (abs(radial(block,m)[0]) for m in models)
        rgb[(e<1.2)&(e<f)] = [55,150,245]
        rgb[(f<1.2)&(f<e)] = [65,205,105]
        if tree:
            rgb[tree.query(block,distance_upper_bound=1.0)[0]<1.0] = [255,0,0]
    extras,extra_colors = [all_q],[np.tile([255,0,0],(len(all_q),1))]
    if paths:
        with (out/"poses_camera.csv").open("x",newline="") as f:
            writer = csv.writer(f)
            writer.writerow("segment,index,s_mm,x_mm,y_mm,z_mm,qx,qy,qz,qw,Xx,Xy,Xz,Zx,Zy,Zz,main_support_mm,branch_support_mm,block_shift_mm".split(","))
            for seg,(xyz,frames,dist,spread,arc,_) in enumerate(paths,1):
                quats = Rotation.from_matrix(frames).as_quat()
                for i,(point,R,quat) in enumerate(zip(xyz,frames,quats)):
                    if i and quat@quats[i-1]<0:
                        quat *= -1
                    writer.writerow([seg,i,*np.round(np.r_[arc[i],point,quat,R[:,0],R[:,2],dist[i],spread[i]],8)])
                    if i%5==0:
                        for axis,color in [(0,[255,170,0]),(2,[195,0,255])]:
                            # Draw the torch shaft on the accessible side of the
                            # groove; positive Z points from that shaft to the tip.
                            offsets = np.linspace(.25,6,24) * (1 if axis==0 else -1)
                            extras.append(point+offsets[:,None]*R[:,axis])
                            extra_colors.append(np.tile(color,(24,1)))
    colored_ply(out/"review.ply",np.vstack([points,*extras]),np.vstack([colors,*extra_colors]))
    if paths:
        colored_ply(out/"path_axes.ply",np.vstack(extras),np.vstack(extra_colors))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input",type=Path,required=True)
    parser.add_argument("--output-root",type=Path,default=Path.home()/"pointdata/seam_results")
    args = parser.parse_args()
    path = args.input.expanduser().resolve(strict=True)
    out = args.output_root.expanduser().resolve() / ("seam_"+datetime.now().strftime("%Y%m%d_%H%M%S")+"_"+uuid.uuid4().hex[:8])
    staging = out.with_name("."+out.name+".partial")
    staging.mkdir(parents=True,exist_ok=False)
    report = dict(input=str(path),input_sha256=hashlib.sha256(path.read_bytes()).hexdigest(),
                  task_id=out.name,frame="camera",unit="mm",status="incomplete",version="pipe-v1",
                  algorithm_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
                  pose_convention="X along segment, positive Z toward joint; camera<-TCP candidate only",
                  execution_authorized=False)
    try:
        points=read_ply(path)
        models,info,angle,paths,evidence=extract(points)
        write_outputs(staging,points,models,paths)
        with (staging/"arc_evidence.csv").open("x",newline="") as f:
            writer=csv.writer(f)
            writer.writerow(["root","theta_deg","intersection_exists","main_third_neighbor_mm",
                             "branch_third_neighbor_mm","block_shift_mm","local_pass","arc_retained"])
            writer.writerows(evidence)
        report.update(cylinders=info,acute_axis_angle_deg=angle,segments=len(paths),
                      supported_length_mm=sum(p[4][-1] for p in paths),
                      path_points=sum(len(p[0]) for p in paths),
                      status="review_required" if paths else "rejected_no_supported_arc")
        if paths:
            from review_batch import review_view
            report["camera_overlay_status"] = review_view(staging, report)
    except InsufficientEvidence as e:
        report.update(status="rejected_insufficient_geometry",reason=str(e))
    finally:
        (staging/"report.json").write_text(json.dumps(report,indent=2,allow_nan=False)+"\n")
    staging.rename(out)
    print(out, report["status"], flush=True)
    return 0 if report["status"]=="review_required" else 2


if __name__=="__main__":
    raise SystemExit(main())
