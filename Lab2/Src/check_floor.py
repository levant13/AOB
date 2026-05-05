"""
check_floor.py — Query kích thước Floor và pose robot ban đầu từ CoppeliaSim.
Chạy khi CoppeliaSim đang mở (không cần start simulation).
"""

from coppeliasim_zmqremoteapi_client import RemoteAPIClient


def main():
    client = RemoteAPIClient()
    sim = client.require("sim")

    print("=== Scene objects ===")
    objects = sim.getObjectsInTree(sim.handle_scene)
    for h in objects:
        name = sim.getObjectAlias(h, 1)
        print(f"  [{h:3d}] {name}")

    print("\n=== Tìm Floor ===")
    # Thử các tên thường gặp
    floor_handle = None
    for candidate in ["/Floor", "/floor", "/ResizableFloor_5_25",
                      "/ResizableFloor", "/Ground", "/Plane"]:
        try:
            floor_handle = sim.getObject(candidate)
            print(f"  Tìm thấy: '{candidate}'  handle={floor_handle}")
            break
        except Exception:
            pass

    if floor_handle is None:
        # Thử tìm theo type = shape (type 0) trong danh sách
        print("  Không tìm thấy tên chuẩn, liệt kê tất cả shapes:")
        for h in objects:
            if sim.getObjectType(h) == 0:  # sim.object_shape_type = 0
                name = sim.getObjectAlias(h, 1)
                try:
                    bbox = sim.getShapeBB(h)
                    print(f"    [{h}] {name}  bbox={[round(v,3) for v in bbox]}")
                except Exception:
                    print(f"    [{h}] {name}  (không lấy được bbox)")
    else:
        try:
            bbox = sim.getShapeBB(floor_handle)
            # bbox có thể là list of list hoặc flat list tùy version
            if hasattr(bbox[0], '__iter__'):
                flat = [v for sub in bbox for v in sub]
            else:
                flat = list(bbox)
            print(f"  getShapeBB raw: {flat}")
            print(f"  => Floor size: {flat[0]:.4f} m (X)  x  {flat[1]:.4f} m (Y)  x  {flat[2]:.4f} m (Z)")
        except Exception as e:
            print(f"  Lỗi getShapeBB: {e}")

        pos = sim.getObjectPosition(floor_handle, -1)
        print(f"  Vị trí tâm Floor: x={pos[0]:.3f}  y={pos[1]:.3f}  z={pos[2]:.3f}")

    print("\n=== Robot pose ===")
    try:
        robot = sim.getObject("/PioneerP3DX")
        pos   = sim.getObjectPosition(robot, -1)
        print(f"  Robot: x={pos[0]:.3f}  y={pos[1]:.3f}  z={pos[2]:.3f}")
    except Exception as e:
        print(f"  Không lấy được robot: {e}")


if __name__ == "__main__":
    main()
