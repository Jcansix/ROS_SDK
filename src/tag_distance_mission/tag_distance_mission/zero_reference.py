"""Confirmed, per-station zero updates using the existing atomic save path."""
import math

from tag_distance_mission.geometry import mean_pose
from tag_distance_mission.reflector import observed_tag, reference_stations
from tag_distance_mission.route import DEFAULT_ROUTE
from tag_distance_mission.teaching import get_station, save_station_reference


def zero_observation(original, target):
    if type(target) is not int or original.get('reference_mode') != 'reflector_next_tag':
        raise ValueError('验零写入仅支持已采集的角反停车点')
    if target not in reference_stations(DEFAULT_ROUTE, 'reflector_next_tag'):
        raise ValueError('当前验零工具支持16到0路线的目标Tag16到1')
    entry = get_station(original, target)
    if not isinstance(entry, dict) or 'camera_from_tag' not in entry:
        raise ValueError(f'Tag {target} 没有原视觉参考，不能通过验零创建新点')
    observation = entry.get('observation_tag_id')
    expected = observed_tag(DEFAULT_ROUTE, DEFAULT_ROUTE.index(target), 'reflector_next_tag')
    if type(observation) is not int or observation != expected:
        raise ValueError(f'目标Tag {target} 必须观察Tag {expected}，参考文件对应关系错误')
    return observation


def commit_zero_reference(path, original, target, samples, *, confirmed=False):
    if confirmed is not True:
        raise ValueError('必须明确确认当前实物停车位置准确，才能写入参考')
    observation = zero_observation(original, target)
    if len(samples) < 3:
        raise ValueError('稳定样本不足')
    stamps = [s[0] for s in samples]
    if (any(not math.isfinite(s) or s <= 0 for s in stamps) or
            any(not 0 < b-a <= .5 for a,b in zip(stamps, stamps[1:]))):
        raise ValueError('样本时间戳重复、无效或间隔超过0.5秒，请重新采样')
    matrix = mean_pose([s[1] for s in samples])
    return save_station_reference(path, original, target, matrix, len(samples), stamps[-1],
                                  overwrite=True, observation_tag_id=observation)
