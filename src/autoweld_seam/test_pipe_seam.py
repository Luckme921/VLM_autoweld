"""Known-geometry regressions in camera mm. No ROS or hardware."""
import numpy as np
import pytest

from pipe_seam import InsufficientEvidence, basis, extract, intersection, radial, runs


def tee(angle, center=(95., 70., 300.)):
    rng = np.random.default_rng(5)
    a = np.deg2rad(angle)
    c = np.array(center)
    # Different from the two nominal diameters supplied for real workpieces.
    truth = [(c, np.array([1., 0., 0.]), 42.),
             (c, np.array([np.cos(a), 0., -np.sin(a)]), 19.)]
    surfaces = []
    for i,model in enumerate(truth):
        ctr, axis, radius = model
        u,v = basis(axis)
        theta = rng.uniform(0,2*np.pi,80000)
        axial = rng.uniform(20 if i else -75,105 if i else 75,len(theta))
        normal = np.cos(theta)[:,None]*u + np.sin(theta)[:,None]*v
        pts = ctr + axial[:,None]*axis + radius*normal
        outside = radial(pts,truth[1-i])[0] >= 0
        # Synthetic sensor is in front of both visible surfaces. Remove an
        # entire slab to test that local evidence cannot jump a missing arc.
        keep = outside & ((pts*normal).sum(axis=1)<0) & (abs(pts[:,0]-c[0])>7)
        surfaces.append(pts[keep]+rng.normal(0,.04,(keep.sum(),3)))
    return np.vstack(surfaces), truth


@pytest.mark.parametrize("angle",[90,60])
def test_visible_saddle_and_frames(angle):
    cloud, truth = tee(angle)
    models,_,fitted,paths,_ = extract(cloud)
    assert np.allclose([m[2] for m in models],[42,19],atol=.4)
    assert fitted == pytest.approx(angle,abs=.4)
    assert paths
    for xyz,R,_,_,arc,_ in paths:
        assert np.all(np.diff(arc)>0)
        for m in truth:
            assert abs(radial(xyz,m)[0]).max()<.4
        assert np.allclose(R.transpose(0,2,1)@R,np.eye(3),atol=1e-7)
        assert np.allclose(np.linalg.det(R),1)
        assert np.all((np.diff(xyz,axis=0)*R[:-1,:,0]).sum(1)>0)
        assert np.all(np.abs(xyz[:,0]-truth[0][0][0])>3)
        for m in truth:
            assert ((R[:,:,2]*radial(xyz,m)[1]).sum(1)<0).all()


def test_parallel_rejected_and_wrap_gap_split():
    m = (np.zeros(3),np.array([0,0,1.]),10.)
    with pytest.raises(InsufficientEvidence):
        intersection([m,m],np.zeros(8),1)
    assert [v.tolist() for v in runs(np.array([1,0,1,1,0,1],bool))] == [[2,3],[5,0]]


def test_plane_has_no_pipe_seam():
    x,y = np.meshgrid(np.arange(40.),np.arange(40.))
    cloud = np.column_stack([x.ravel(),y.ravel(),np.full(x.size,300.)])
    with pytest.raises(InsufficientEvidence):
        extract(cloud)


def test_end_on_view_without_branch_side_is_rejected():
    cloud,_ = tee(90, center=(0.,0.,300.))
    with pytest.raises(InsufficientEvidence):
        extract(cloud)


def test_overlay_uses_archived_capture_after_preview_expires(tmp_path):
    import cv2
    import yaml
    from review_batch import photo_overlay

    roi = tmp_path / "roi"
    out = tmp_path / "result"
    roi.mkdir()
    out.mkdir()
    raw = tmp_path / "expired_preview" / "raw" / "pointcloud.ply"
    (roi / "source.yaml").write_text(yaml.safe_dump({"source_ply": str(raw)}))
    cloud = roi / "roi_pointcloud.ply"
    assert photo_overlay(out, cloud) == "missing_same_capture_image_or_snapshot"
    original = np.full((80,100,3), 40, dtype=np.uint8)
    assert cv2.imwrite(str(roi / "image_2d.png"),original)
    k = dict(fx=100,fy=100,cx=50,cy=40)
    metadata = dict(files=dict(pointcloud=str(raw),image_2d=str(raw.with_name("image_2d.png"))),
                    intrinsics=dict(texture=k,depth=k,depth_to_texture_rotation=np.eye(3).tolist(),
                                    depth_to_texture_translation_mm=[0,0,0]),
                    image_size=[100,80],depth_size=[100,80])
    snapshot = roi / "camera_snapshot.yaml"
    snapshot.write_text(yaml.safe_dump(metadata))
    (out/"poses_camera.csv").write_text("segment,x_mm,y_mm,z_mm\n1,0,0,100\n1,10,0,100\n")
    assert photo_overlay(out, cloud) == "projected_with_capture_intrinsics"
    overlay = cv2.imread(str(out/"camera_overlay.jpg"))
    assert int(overlay[40,55,2])-int(overlay[40,55,0]) > 100
    assert (out/"image_2d.png").read_bytes() == (roi/"image_2d.png").read_bytes()
    metadata["files"]["image_2d"] = str(tmp_path/"other_capture/image_2d.png")
    snapshot.write_text(yaml.safe_dump(metadata))
    assert photo_overlay(out, cloud) == "snapshot_source_mismatch"
