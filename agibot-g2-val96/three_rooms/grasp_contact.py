"""Detect opposing pad contacts with the same free body, not a desk or wall."""
import mujoco as mj


def pinched_body(model, data, side):
    pads = [model.geom(f'gripper_{side}_{jaw}_pad').id for jaw in ('inner', 'outer')]
    hits = [set(), set()]
    for k, contact in enumerate(data.contact):
        if contact.efc_address < 0 or data.efc_force[contact.efc_address] <= 0:
            continue
        for geom, other in (contact.geom, contact.geom[::-1]):
            if geom in pads:
                body = model.body(model.geom_bodyid[other])
                if body.jntnum[0] and model.jnt_type[body.jntadr[0]] == mj.mjtJoint.mjJNT_FREE:
                    hits[pads.index(geom)].add(body.name)
    shared = hits[0] & hits[1]
    return next(iter(shared)) if len(shared) == 1 else None
