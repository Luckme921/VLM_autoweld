"""Make a contact sheet and index for one explicit offline results directory."""
import argparse
import csv
import json
import shutil
from pathlib import Path

import cv2
import numpy as np
import yaml


def preview(folder, width=480, height=320):
    with (folder/"review.ply").open("rb") as f:
        while True:
            line = f.readline()
            if line == b"end_header\n":
                break
            if not line:
                raise ValueError("incomplete review PLY header")
        data = np.fromfile(f, dtype=[("xyz","<f4",3),("rgb","u1",3)])
    data = data[data["xyz"][:,2]>0]
    image = np.full((height,width,3),34,dtype=np.uint8)
    if not len(data):
        cv2.putText(image,"No points in front of camera",(12,34),
                    cv2.FONT_HERSHEY_SIMPLEX,.6,(230,230,230),1,cv2.LINE_AA)
        return image
    points = data["xyz"]
    xy = points[:,:2] / points[:,2,None]
    low,high = np.min(xy,axis=0), np.max(xy,axis=0)
    scale = min(np.array([width-30,height-50])/np.maximum(high-low,1e-12))
    def project(v):
        return np.int32((v-low)*scale + [12,34])
    uv = project(xy)
    back_first = np.argsort(-points[:,2])
    u,v = uv[back_first].T
    image[v,u] = data["rgb"][back_first,::-1]
    poses = np.atleast_1d(np.genfromtxt(folder/"poses_camera.csv",delimiter=",",names=True))
    for seg in np.unique(poses["segment"]):
        row = poses[poses["segment"]==seg]
        if np.any(row["z_mm"]<=0):
            continue
        curve = np.column_stack([row["x_mm"],row["y_mm"]])/row["z_mm"][:,None]
        cv2.polylines(image,[project(curve)],False,(25,25,255),2,cv2.LINE_AA)

    return image


def photo_overlay(folder, source_ply):
    """Use only an explicitly paired capture; keep the photograph for reproducibility."""
    source = source_ply.parent / "source.yaml"
    if source.is_file():
        doc = yaml.safe_load(source.read_text())
        if not isinstance(doc,dict) or not isinstance(doc.get("source_ply"),str):
            return "invalid_source_record"
        original = Path(doc["source_ply"])
        if not original.is_absolute():
            return "invalid_source_record"
        candidates = [source.parent, original.parent]
    elif source_ply.parent.name == "process" and source_ply.name == "roi_pointcloud.ply":
        original = source_ply.parent.parent / "raw/pointcloud.ply"
        candidates = [original.parent]
    else:
        original = source_ply
        candidates = [original.parent]
    for raw in candidates:
        snap, png = raw/"camera_snapshot.yaml", raw/"image_2d.png"
        if not (snap.is_file() and png.is_file()):
            continue
        meta = yaml.safe_load(snap.read_text())
        files = meta["files"]
        if (files.get("pointcloud") != str(original) or
                files.get("image_2d") != str(original.with_name("image_2d.png"))):
            return "snapshot_source_mismatch"
        k = meta["intrinsics"]
        if (meta.get("image_size") != meta.get("depth_size")
                or not np.allclose(k["depth_to_texture_rotation"],np.eye(3),atol=1e-8,rtol=0)
                or not np.allclose(k["depth_to_texture_translation_mm"],0,atol=1e-8)
                or k["texture"] != k["depth"]):
            return "projection_model_unverified"
        photo = cv2.imread(str(png))
        if photo is None or list(photo.shape[1::-1]) != meta.get("image_size"):
            return "image_size_mismatch"
        poses = np.atleast_1d(np.genfromtxt(folder/"poses_camera.csv",delimiter=",",names=True))
        cam = k["texture"]
        for seg in np.unique(poses["segment"]):
            row = poses[poses["segment"]==seg]
            if np.any(row["z_mm"]<=0):
                return "nonpositive_projection_depth"
            xy = np.column_stack([cam["fx"]*row["x_mm"]/row["z_mm"]+cam["cx"],
                                  cam["fy"]*row["y_mm"]/row["z_mm"]+cam["cy"]])
            if not np.isfinite(xy).all() or np.any(xy<0) or np.any(xy>=meta["image_size"]):
                return "path_outside_image"
            cv2.polylines(photo,[np.rint(xy).astype(np.int32)],False,(0,0,255),2,cv2.LINE_AA)
        if not cv2.imwrite(str(folder/"camera_overlay.jpg"),photo):
            raise OSError("could not write image overlay")
        shutil.copyfile(png, folder/"image_2d.png")
        shutil.copyfile(snap, folder/"camera_snapshot.yaml")
        return "projected_with_capture_intrinsics"
    return "missing_same_capture_image_or_snapshot"


def review_view(folder, report):
    img = preview(folder,width=1200,height=800)
    if not cv2.imwrite(str(folder/"cloud_projection.png"),img):
        raise OSError("could not write point cloud projection")
    try:
        return photo_overlay(folder,Path(report["input"]))
    except (yaml.YAMLError, KeyError, TypeError, ValueError, AttributeError) as error:
        return f"invalid_image_metadata: {error}"


def main(root):
    rows=[]
    tiles=[]
    photos=[]
    reports = [json.loads(p.read_text()) for p in root.glob("seam_*/report.json")]
    for d in sorted(reports,key=lambda doc:doc["input"]):
        capture=Path(d["input"]).parts[-3]
        folder=root/d["task_id"]
        angle=d.get("acute_axis_angle_deg")
        rows.append([capture,d["task_id"],d["status"],angle,
                     *[c.get("diameter_mm") for c in d.get("cylinders",[{},{}])],
                     d.get("segments",0),d.get("path_points",0),d.get("supported_length_mm",0),d["input"],
                     d.get("camera_overlay_status","")])
        if d["status"]=="review_required":
            if "camera_overlay_status" not in d:
                rows[-1][-1] = review_view(folder,d)
            img=preview(folder)
            cv2.putText(img,f"{capture.removeprefix('preview_')}  {angle:.1f} deg",
                        (7,20),cv2.FONT_HERSHEY_SIMPLEX,.38,(230,230,230),1,cv2.LINE_AA)
            tiles.append(img)
            if rows[-1][-1] == "projected_with_capture_intrinsics":
                photo = cv2.imread(str(folder/"camera_overlay.jpg"))
                if photo is not None:
                    height = round(600*photo.shape[0]/photo.shape[1])
                    thumb = cv2.resize(photo,(600,height),interpolation=cv2.INTER_AREA)
                    label = np.full((26,600,3),34,np.uint8)
                    cv2.putText(label,capture,(5,18),cv2.FONT_HERSHEY_SIMPLEX,.5,(240,240,240),1,cv2.LINE_AA)
                    photos.append(np.vstack([label,thumb]))
    with (root/"index.csv").open("w",newline="") as f:
        w=csv.writer(f)
        w.writerow(["source_view","result_folder","status","acute_angle_deg","main_diameter_mm",
                    "branch_diameter_mm","segments","pose_count","length_mm","input","camera_overlay_status"])
        w.writerows(rows)
    if tiles:
        while len(tiles)%3:
            tiles.append(np.zeros_like(tiles[0]))
        if not cv2.imwrite(str(root/"overview.jpg"),np.vstack([np.hstack(tiles[i:i+3])
                           for i in range(0,len(tiles),3)])):
            raise OSError("could not write overview")
    if photos:
        max_height = max(p.shape[0] for p in photos)
        photos = [cv2.copyMakeBorder(p,0,max_height-p.shape[0],0,0,cv2.BORDER_CONSTANT) for p in photos]
        if len(photos)%2:
            photos.append(np.zeros_like(photos[0]))
        if not cv2.imwrite(str(root/"photos_overview.jpg"),
                           np.vstack([np.hstack(photos[i:i+2]) for i in range(0,len(photos),2)])):
            raise OSError("could not write photographic overview")


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("result_root",type=Path)
    main(parser.parse_args().result_root)
