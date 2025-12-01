use crate::{Transforms, Vec3, UserJointData};

// FIXME: waiting on a bugfix for rapier that has to do with the PR for adjusting motor velocity
// currently it also adjusts the position of the joints
// see https://github.com/stillonearth/bevy_urdf/pull/9
pub(crate) fn update_joints(joint_transforms: &Transforms, target_angles: &mut [f32], target_velocities: &mut [f32], read_angles: &[f32], read_velocities: &[f32]) -> Option<UserJointData> {
    let mut positions: Vec<Vec3> = vec![];

    for i in 0..target_angles.len() {
        let prev = positions.last().map(Clone::clone).unwrap_or_default();

        let cur = joint_transforms.local_transforms.get(i).map(|iso| iso.translation).unwrap_or_default();

        positions.push(Vec3::new(cur.x + prev.x, cur.y + prev.y, cur.z + prev.z));
    }

    Some(UserJointData {
        positions,
        velocities: vec![],
    })
}
