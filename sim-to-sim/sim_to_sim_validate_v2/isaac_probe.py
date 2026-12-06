import os, sys, json
from pathlib import Path
original = Path(os.environ["ISAAC_A0509_ROOT"]) / "app/a0509_control_app.py"
source = original.read_text()
needle = "            smoke_report = runtime.smoke_report(include_plan=args.smoke_plan)"
assert source.count(needle) == 1, "Original app changed; inspect before patching"
injection = """
            import os as _probe_os
            from pathlib import Path as _ProbePath
            from pxr import Usd, UsdGeom
            cache = UsdGeom.XformCache(Usd.TimeCode.Default())
            transforms = {}
            for prim in stage.Traverse():
                if str(prim.GetPath()).startswith('/World/a0509') and prim.GetName() in (
                    'base','link_1','link_2','link_3','link_4','link_5','link_6',
                    'tool0','tool1_1','tool1_2','left_Camera','right_Camera'):
                    mat = cache.GetLocalToWorldTransform(prim)
                    transforms[str(prim.GetPath())] = np.asarray(mat).T.tolist()
            ep, eq = runtime.planner.get_end_effector_pose()
            probe = {'joint_names': list(robot.dof_names),
                     'qpos': np.asarray(robot.get_joint_positions()).tolist(),
                     'qvel': np.asarray(robot.get_joint_velocities()).tolist(),
                     'usd_world_matrices_column': transforms,
                     'planner_ee_position': np.asarray(ep).tolist(),
                     'planner_ee_quaternion_wxyz': np.asarray(eq).tolist(),
                     'camera_pose_world_api': {}}
            for name, camera in cameras.items():
                cp, cq = camera.get_world_pose(camera_axes='world')
                probe['camera_pose_world_api'][name] = {
                    'position': np.asarray(cp).tolist(), 'quaternion_wxyz': np.asarray(cq).tolist()}
            _ProbePath(_probe_os.environ['VALIDATE_DIR'], 'isaac_probe.json').write_text(json.dumps(probe, indent=2))
"""
source = source.replace(needle, injection + "\n" + needle)
sys.argv[0] = str(original)
sys.path.insert(0, str(original.parent))
exec(compile(source, str(original), 'exec'), {'__name__':'__main__','__file__':str(original), 'os':os, 'Path':Path, 'json':json})
