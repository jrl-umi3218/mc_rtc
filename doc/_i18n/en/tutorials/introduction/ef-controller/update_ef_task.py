# Get the current objective
pt = self.efTask.get_ef_pose()
# Update the rotation and position objective
# You need to import sva and math modules if you have not already
self.efTask.set_ef_pose(
    sva.PTransformd(sva.RotY(-math.pi / 2), eigen.Vector3d(0.5, -0.5, 1.2))
)
