class TagReferenceCollector:
    """Collect and average stable AprilTag pose samples for one endpoint."""

    def __init__(self, tag_id, sample_count):
        self.tag_id = int(tag_id)
        self.sample_count = max(1, int(sample_count))
        self.samples = []

    def add(self, pose):
        if len(pose) != 7 or int(pose[0]) != self.tag_id:
            return False
        if len(self.samples) >= self.sample_count:
            return True
        self.samples.append([float(value) for value in pose[1:]])
        return len(self.samples) == self.sample_count

    def reference(self):
        if len(self.samples) != self.sample_count:
            raise RuntimeError('reference samples are incomplete')
        mean = [
            sum(sample[index] for sample in self.samples) / len(self.samples)
            for index in range(6)
        ]
        return {
            'tag_id': self.tag_id,
            'sample_count': len(self.samples),
            'translation': mean[:3],
            'rotation': mean[3:],
        }


def reference_yaml(reference):
    translation = ', '.join(f'{value:.10g}' for value in reference['translation'])
    rotation = ', '.join(f'{value:.10g}' for value in reference['rotation'])
    return '\n'.join([
        f"tag_{reference['tag_id']}:",
        f"  sample_count: {reference['sample_count']}",
        f'  translation: [{translation}]',
        f'  rotation: [{rotation}]',
        '',
    ])
