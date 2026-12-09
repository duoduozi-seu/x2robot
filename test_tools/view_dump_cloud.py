#!/usr/bin/env python3
"""从 grasp_box 调试目录重建并交互查看真彩色点云。坐标为 RGB 相机光学系，单位米。"""

import argparse
from pathlib import Path
import sys

import cv2
import numpy as np
import vtk
from vtk.util.numpy_support import numpy_to_vtk

PROJECT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PROJECT))

from grasp_box_geometry.rgbd_align import align_disparity_to_rgb_mask
from grasp_box_vision.camera_capture import load_head_camera_calibration


def read_image(path, mode):
    image = cv2.imread(str(path), mode)
    if image is None:
        raise ValueError(f"无法读取图像 {path}")
    return image


def load_cloud(directory, calibration, target_only):
    bgr = read_image(directory / "orig_rgb.png", cv2.IMREAD_COLOR)
    if bgr.shape[1::-1] != calibration.rgb.image_size:
        raise ValueError(f"orig_rgb.png 的尺寸与 RGB 标定不符：{bgr.shape}")
    disparity = np.load(directory / "disparity_f16.npy", allow_pickle=False)
    if target_only:
        mask = read_image(directory / "target_mask_orig.png", cv2.IMREAD_GRAYSCALE)
    else:
        mask = np.full(bgr.shape[:2], 255, dtype=np.uint8)
    cloud = align_disparity_to_rgb_mask(
        disparity, mask, calibration, mask_erode_px=3 if target_only else 0,
    )
    u, v = np.rint(cloud.pixels_uv).astype(np.intp).T
    rgb = bgr[v, u, ::-1]
    return cloud.points_cam.astype(np.float32), np.ascontiguousarray(rgb)


def make_polydata(xyz, rgb):
    points = vtk.vtkPoints()
    points.SetData(numpy_to_vtk(xyz, deep=True))
    data = vtk.vtkPolyData()
    data.SetPoints(points)
    colors = numpy_to_vtk(rgb, deep=True)
    colors.SetName("RGB")
    data.GetPointData().SetScalars(colors)
    vertices = vtk.vtkVertexGlyphFilter()
    vertices.SetInputData(data)
    vertices.Update()
    return vertices.GetOutput()


def view_cloud(data, xyz, calibration, target_only, title, snapshot):
    mapper = vtk.vtkPolyDataMapper()
    mapper.SetInputData(data)
    mapper.SetColorModeToDirectScalars()
    actor = vtk.vtkActor()
    actor.SetMapper(mapper)
    actor.GetProperty().LightingOff()
    actor.GetProperty().SetPointSize(6 if target_only else 2)

    renderer = vtk.vtkRenderer()
    renderer.AddActor(actor)
    renderer.SetBackground(0.12, 0.14, 0.16)
    camera = renderer.GetActiveCamera()
    camera.SetViewUp(0, -1, 0)
    width, height = calibration.rgb.image_size
    fy = calibration.rgb.camera_matrix[1, 1]
    camera.SetViewAngle(np.degrees(2 * np.arctan(height / (2 * fy))))
    if target_only:
        center = np.median(xyz, axis=0)
        distance = max(float(np.ptp(xyz, axis=0).max()) * 1.8, 0.01)
        camera.SetPosition(center[0], center[1], center[2] - distance)
        camera.SetFocalPoint(*center)
    else:
        camera.SetPosition(0, 0, 0)
        camera.SetFocalPoint(0, 0, np.median(xyz[:, 2]))
    renderer.ResetCameraClippingRange()

    window = vtk.vtkRenderWindow()
    window.AddRenderer(renderer)
    window.SetSize(1024, round(1024 * height / width))
    window.SetWindowName(title)
    if snapshot:
        window.SetOffScreenRendering(1)
        window.Render()
        capture = vtk.vtkWindowToImageFilter()
        capture.SetInput(window)
        writer = vtk.vtkPNGWriter()
        writer.SetInputConnection(capture.GetOutputPort())
        writer.SetFileName(str(snapshot))
        writer.Write()
        if writer.GetErrorCode():
            raise OSError(f"无法保存预览图 {snapshot}")
    else:
        interactor = vtk.vtkRenderWindowInteractor()
        interactor.SetRenderWindow(window)
        interactor.SetInteractorStyle(vtk.vtkInteractorStyleTrackballCamera())
        window.Render()
        interactor.Start()
    window.Finalize()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path, help="包含视差和 orig_rgb.png 的调试目录")
    parser.add_argument("--target-only", action="store_true", help="仅显示目标掩膜内的点")
    parser.add_argument("--calibration", type=Path, default=PROJECT / "config/head_camera_calibration.yaml")
    parser.add_argument("--ply", type=Path, help="写出带 RGB 的 PLY 文件并退出")
    parser.add_argument("--snapshot", type=Path, help="将预览保存为 PNG 并退出")
    args = parser.parse_args()
    try:
        calibration = load_head_camera_calibration(args.calibration.resolve())
        xyz, rgb = load_cloud(args.directory, calibration, args.target_only)
        data = make_polydata(xyz, rgb)
        print(f"{len(xyz):,} 个彩色点 | {calibration.rgb_optical_frame} | 米", flush=True)
        if args.ply:
            writer = vtk.vtkPLYWriter()
            writer.SetInputData(data)
            writer.SetArrayName("RGB")
            writer.SetFileTypeToBinary()
            writer.SetFileName(str(args.ply))
            if not writer.Write() or writer.GetErrorCode():
                raise OSError(f"无法保存点云 {args.ply}")
        if args.snapshot or not args.ply:
            view_cloud(data, xyz, calibration, args.target_only, args.directory.name, args.snapshot)
    except (OSError, ValueError, RuntimeError) as exc:
        parser.exit(1, f"{exc}\n")


if __name__ == "__main__":
    main()
