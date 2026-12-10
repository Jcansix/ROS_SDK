def pose_vector(tag_id, translation, rotation):
    """Return a stable tag-pose payload: ID, translation, then Rodrigues rotation."""
    return [
        float(tag_id),
        float(translation[0]), float(translation[1]), float(translation[2]),
        float(rotation[0]), float(rotation[1]), float(rotation[2]),
    ]
