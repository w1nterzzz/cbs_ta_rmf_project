from pathlib import Path
import yaml


def resolve_repos_root(base_dir: Path) -> Path:
    """find repos/ root folder from standalone or main project dir"""
    if base_dir.parent.name == 'cbs_ta_rmf_project':
        return base_dir.parent.parent
    return base_dir.parent


def make_charger_props(bot_name: str) -> dict:
    """build traffic_editor charger and spawn attributes for one bot"""
    return {
        'is_charger': [4, True],
        'is_holding_point': [4, True],
        'is_parking_spot': [4, True],
        'spawn_robot_name': [1, bot_name],
        'spawn_robot_type': [1, 'Open-RMF/TinyRobot'],
    }


def main() -> None:
    """generate 5-bot office map, fleet config and launch files"""
    base_dir = Path(__file__).resolve().parent
    repos_root = resolve_repos_root(base_dir)
    src_root = repos_root / 'stage4' / 'rmf_demos_ws' / 'src' / 'rmf_demos'

    # 1. derive office_5robots.building.yaml with 3 extra leaf-alcove spawns
    map_dir = src_root / 'rmf_demos_maps' / 'maps' / 'office'
    with open(map_dir / 'office.building.yaml', 'r', encoding='utf-8') as f:
        building = yaml.safe_load(f)

    all_bots = [f'tinyRobot{i}' for i in range(1, 6)]
    building['crowd_sim']['agent_groups'][0]['agents_name'] = all_bots
    building['crowd_sim']['agent_groups'][0]['agents_number'] = len(all_bots)

    verts = building['levels']['L1']['vertices']
    extra_spawns = [
        (58, 'supplies', 'tinyRobot3', verts[58][1]),
        (62, 'tinyRobot4_charger', 'tinyRobot4', 1015.0),
        (63, 'tinyRobot5_charger', 'tinyRobot5', 1015.0),
    ]
    for v_idx, wp_name, bot_name, py in extra_spawns:
        verts[v_idx] = [
            verts[v_idx][0],
            py,
            0,
            wp_name,
            make_charger_props(bot_name),
        ]

    # route chargers 4 & 5 north into wide central corridor (avoid south wall drawers)
    for lane in building['levels']['L1']['lanes']:
        if lane[0] == 54 and lane[1] == 62:
            lane[0], lane[1] = 60, 62
        elif lane[0] == 53 and lane[1] == 63:
            lane[0], lane[1] = 61, 63

    with open(map_dir / 'office_5robots.building.yaml', 'w', encoding='utf-8') as f:
        yaml.safe_dump(building, f, sort_keys=False)

    # 2. derive 5-bot fleet config yaml (responsive_wait on for all 5 bots)
    cfg_dir = src_root / 'rmf_demos' / 'config' / 'office'
    with open(cfg_dir / 'tinyRobot_config.yaml', 'r', encoding='utf-8') as f:
        fleet_cfg = yaml.safe_load(f)

    robots_cfg = fleet_cfg['rmf_fleet']['robots']
    robots_cfg['tinyRobot1'] = {'charger': 'tinyRobot1_charger'}
    for _, wp_name, bot_name, _ in extra_spawns:
        robots_cfg[bot_name] = {'charger': wp_name}

    with open(cfg_dir / 'tinyRobot_5_config.yaml', 'w', encoding='utf-8') as f:
        yaml.safe_dump(fleet_cfg, f, sort_keys=False)

    # 3. derive rmf_demos and rmf_demos_gz launch xml files
    demo_launch = src_root / 'rmf_demos' / 'launch'
    xml_text = (demo_launch / 'office.launch.xml').read_text(encoding='utf-8')
    xml_text = (
        xml_text
        .replace('office/office.building.yaml', 'office/office_5robots.building.yaml')
        .replace('maps/office/nav_graphs/0.yaml', 'maps/office_5robots/nav_graphs/0.yaml')
        .replace('config/office/tinyRobot_config.yaml', 'config/office/tinyRobot_5_config.yaml')
    )
    (demo_launch / 'office_5robots.launch.xml').write_text(xml_text, encoding='utf-8')

    gz_launch = src_root / 'rmf_demos_gz' / 'launch'
    gz_text = (gz_launch / 'office.launch.xml').read_text(encoding='utf-8')
    gz_text = (
        gz_text
        .replace('office.launch.xml', 'office_5robots.launch.xml')
        .replace('value="office"', 'value="office_5robots"')
    )
    (gz_launch / 'office_5robots.launch.xml').write_text(gz_text, encoding='utf-8')
    print('generated office_5robots scene files')


if __name__ == '__main__':
    main()
