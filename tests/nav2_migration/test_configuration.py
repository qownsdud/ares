import ast
import copy
import importlib.util
import os
from pathlib import Path
import shlex
import subprocess

import pytest
import yaml
from nav2_config import merge_parameters, robot_configuration

ROOT=Path(__file__).resolve().parents[2]


def load_run():
    spec=importlib.util.spec_from_file_location('run_no_side_effects',ROOT/'int4/run.py')
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    return module


def original(path):
    directory=os.environ.get('ARES_NAV2_BASE_DIR')
    if directory:
        return (Path(directory)/path).read_text()
    return subprocess.check_output(['git','show',f'0c9571e0d5b76458c7e8dd5b92b4c7a4b4f0ea68:{path}'],cwd=ROOT,text=True)


def configs(namespace):
    text=(ROOT/'int4/config/nav2_int4.yaml').read_text()
    base=yaml.safe_load(text.replace('{ns}',namespace).replace('{bt_xml}','/unchanged/nav_bt.xml'))
    override=yaml.safe_load((ROOT/'int4/config/nav2_robot1.yaml').read_text())
    return base,override


def test_robot2_parameters_are_unchanged():
    base,override=configs('robot2');before=copy.deepcopy(base)
    assert robot_configuration(base,override,'robot2',.7)==before
    assert base==before


@pytest.mark.parametrize('speed',[.1,.3,.6,1.0,1.5])
def test_robot1_plugins_costmaps_and_speed(speed):
    base,override=configs('robot1')
    result=robot_configuration(base,override,'robot1',speed)
    controller=result['controller_server']['ros__parameters']
    assert controller['FollowPath']['plugin']=='dwb_core::DWBLocalPlanner'
    assert controller['FollowPath']['max_vel_x']==speed
    assert 'desired_linear_vel' not in controller['FollowPath']
    assert controller['progress_checker']['plugin']=='nav2_controller::PoseProgressChecker'
    assert result['planner_server']==base['planner_server']
    assert result['bt_navigator']==base['bt_navigator']
    for name in ('global_costmap','local_costmap'):
        cfg=result[name][name]['ros__parameters']
        assert cfg['footprint']==base[name][name]['ros__parameters']['footprint']
        assert cfg['inflation_layer']==base[name][name]['ros__parameters']['inflation_layer']
        assert cfg['filters']==['keepout_filter']
        layer=cfg['obstacle_layer']
        assert layer['scan']==base[name][name]['ros__parameters']['obstacle_layer']['scan']
        assert layer['depth']['marking'] and not layer['depth']['clearing']
        assert layer['depth_clear']['clearing'] and not layer['depth_clear']['marking']
        assert layer['observation_sources']=='scan depth depth_clear'


@pytest.mark.parametrize('speed',[0,-1,1.6,float('nan'),float('inf')])
def test_invalid_speed_rejected(speed):
    base,over=configs('robot1')
    with pytest.raises(ValueError):robot_configuration(base,over,'robot1',speed)


def test_plugin_change_drops_old_plugin_keys():
    result=merge_parameters({'node':{'plugin':'old','obsolete':1}}, {'node':{'plugin':'new','param':2}})
    assert result=={'node':{'plugin':'new','param':2}}


@pytest.mark.parametrize('stack',['sim','explore','nav','full'])
@pytest.mark.parametrize('shadow',[False,True])
def test_process_graph_launches_nav2_in_explore_and_full(stack,shadow):
    module=load_run()
    args=module.argument_parser().parse_args(['--log','/tmp/a b','--stack',stack,
            '--slam','shadow' if shadow else 'off','--sim','--headless --lidar1=ray --lidar2 ray'])
    cmds=module.build_commands(args,ROOT,{})
    if stack!='sim':
        assert 'nav2_path_follower.py' in cmds['controller']
        assert 'go2_local_controller' not in str(cmds)
        assert 'cmd_vel_explore' not in str(cmds)
        assert '--params-file' in cmds['planner'] and 'nav2_inputs.py' in cmds['inputs']
        assert '--flat robot1 robot2' in cmds['filter']
        assert 'mission:=true' in cmds['nav'] if stack=='full' else 'mission:=false' in cmds['nav']
        assert ('web' in cmds)==(stack=='full')
    else:
        assert 'nav' not in cmds and 'controller' not in cmds
    assert ('slam' in cmds)==(shadow and stack!='sim')   # --stack sim = 시뮬레이터만 (두 PC 실행)
    for command in cmds.values():
        # Shell syntax validation only, no subprocess in the stack is executed.
        subprocess.run(['bash','-n','-c',command],check=True)


def test_dry_run_does_not_create_log_directory(tmp_path,capsys):
    module=load_run();logs=tmp_path/'not_created'
    assert module.main(['--log',str(logs),'--print-commands'])==0
    assert not logs.exists()
    assert 'nav2_path_follower.py' in capsys.readouterr().out


def test_paths_and_environment_are_shell_quoted():
    module=load_run();args=module.argument_parser().parse_args(['--log','/tmp/log;echo BAD'])
    cmds=module.build_commands(args,Path('/tmp/repo with spaces'),{'YOLO_PY':'/tmp/python;echo BAD',
        'YOLO_WEIGHTS':'/tmp/weights with spaces.pt','ROS_DOMAIN_ID':'77;echo BAD'})
    assert "'/tmp/python;echo BAD'" in cmds['people']
    assert "ROS_DOMAIN_ID='77;echo BAD'" in cmds['mapper']
    assert "'/tmp/repo with spaces/int4/nav.launch.py'" in cmds['nav']


def test_navigation_clients_are_not_blindly_restarted():
    assert {'controller','bridge','planner','nav','inputs','sim'}.issubset(load_run().CRITICAL)


def methods(source,class_name):
    tree=ast.parse(source)
    cls=next(n for n in ast.walk(tree) if isinstance(n,ast.ClassDef) and n.name==class_name)
    return {n.name:ast.dump(n,include_attributes=False) for n in cls.body if isinstance(n,ast.FunctionDef)}


@pytest.mark.parametrize('name',['fit','aside','on_state','on_people','send_people'])          # relay_map: 병원 전체 지도는 웹 (/map_ui) 으로만 줄여 보낸다 (test_bridge_mocked 에서 따로 확인)
def test_mission_specific_policy_is_unchanged(name):
    before=methods(original('int4/mission_bridge.py'),'Bridge')
    after=methods((ROOT/'int4/mission_bridge.py').read_text(),'Bridge')
    assert before[name]==after[name]


def test_camera_patrol_selection_is_unchanged():
    before=methods(original('int4/t1_nodes.py'),'Planner')
    after=methods((ROOT/'int4/t1_nodes.py').read_text(),'Planner')
    assert before['_extract_patrol_points']==after['_extract_patrol_points']


def test_no_custom_path_algorithm_or_velocity_controller_in_new_runtime():
    source=(ROOT/'int4/t1_nodes.py').read_text()
    assert 'M.astar_2d =' not in source and 'import go2_local_controller' not in source
    planner=(ROOT/'int4/nav2_planning.py').read_text()
    assert 'astar_2d(' not in planner and 'dilate_mask(' not in planner
    for name in ('nav2_path_follower.py','nav2_planning.py','nav2_inputs.py'):
        assert 'create_publisher(Twist' not in (ROOT/'int4'/name).read_text()
    assert 'def unstick(' not in (ROOT/'int4/mission_bridge.py').read_text()


def test_every_new_python_source_compiles():
    for p in (ROOT/'int4').glob('*.py'):
        compile(p.read_text(),str(p),'exec')


def test_real_ros_action_schema_when_installed():
    if importlib.util.find_spec('rclpy') is None:
        pytest.skip('ROS2 Jazzy not installed: actual generated action schemas were not imported')
    from nav2_msgs.action import ComputePathToPose, FollowPath, SmoothPath, BackUp, Spin, Wait
    required={ComputePathToPose:['goal','use_start','planner_id'],
              FollowPath:['path','controller_id','goal_checker_id','progress_checker_id'],
              SmoothPath:['path','smoother_id','max_smoothing_duration','check_for_collisions'],
              BackUp:['target','speed','time_allowance'],Spin:['target_yaw','time_allowance'],Wait:['time']}
    for action,fields in required.items():
        for field in fields:assert hasattr(action.Goal(),field)


def test_preflight_plugin_declarations_are_read_only(tmp_path):
    spec=importlib.util.spec_from_file_location('check_runtime',ROOT/'int4/check_nav2_runtime.py')
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    (tmp_path/'plugin.xml').write_text('<class_libraries><library><class name="alias" type="pkg::Class"/></library></class_libraries>')
    (tmp_path/'invalid.xml').write_text('<invalid')
    assert module.declared_plugins(tmp_path)=={'alias','pkg::Class'}
    source=(ROOT/'int4/check_nav2_runtime.py').read_text()
    assert 'send_goal_async' not in source and 'rclpy.init(' not in source


def test_full_area_sets_bounds_for_every_ros_process_and_ray_lidars():
    module=load_run()
    part=module.build_commands(module.argument_parser().parse_args(['--log','/tmp/x','--area','part']),ROOT,{})
    full=module.build_commands(module.argument_parser().parse_args(['--log','/tmp/x','--area','full']),ROOT,{})
    assert not any('INT4_BOUNDS' in c for c in part.values()) and '--area' not in part['sim']
    for name,cmd in full.items():
        if name not in ('sim','web'):
            assert 'INT4_BOUNDS=-48.2,26.8,-4.2,36.8 INT4_MAP=-52,30,-8,40' in cmd,name
    assert '--lidar1 ray' in full['sim'] and '--lidar2 ray' in full['sim'] and '--area full' in full['sim']
    assert '--flat robot1 robot2' in full['filter']
    kept=module.build_commands(module.argument_parser().parse_args(['--log','/tmp/x','--area','full','--sim','--headless --lidar1 rtx']),ROOT,{})
    assert '--lidar1 rtx' in kept['sim'] and '--lidar1 ray' not in kept['sim']


def test_slam_on_remaps_explorer_and_bridge_to_fused_map():
    module=load_run()
    on=module.build_commands(module.argument_parser().parse_args(['--log','/tmp/x','--slam','on']),ROOT,{})
    off=module.build_commands(module.argument_parser().parse_args(['--log','/tmp/x','--slam','off']),ROOT,{})
    for name in ('planner','bridge'):
        assert on[name].endswith('-r /map:=/map_fused') and '/map_fused' not in off[name]
    assert 'mapper --slam-on' in on['mapper'] and 'mission_bridge.py --slam-on' in on['bridge']
    assert 'mode:=on' in on['slam'] and '--slam-scan' in on['sim'] and '--slam' in on['filter']
    assert 'slam' not in off and '/map_fused' not in on['nav'] and '/map_fused' not in on['inputs']


def test_yolo_choice_sets_weights_and_image_size(tmp_path):
    module=load_run()
    base=module.build_commands(module.argument_parser().parse_args(['--log','/tmp/x','--yolo','base','--imgsz','416']),ROOT,{})
    assert f"--weights {ROOT/'yolo11n.pt'} --imgsz 416" in base['people']
    args=module.argument_parser().parse_args(['--log','/tmp/x','--yolo','recall','--imgsz','640','--print-commands'])
    recall=module.build_commands(args,ROOT,{})
    assert 'ares_models/go2_person_yolo11n_recall.pt --imgsz 640' in recall['people']
    forced=module.build_commands(args,ROOT,{'YOLO_WEIGHTS':'/w/x.pt'})
    assert '--weights /w/x.pt' in forced['people']
    assert module.yolo_weights('recall',ROOT,home=tmp_path,dry_run=True)==tmp_path/'ares_models/go2_person_yolo11n_recall.pt'
    assert not (tmp_path/'ares_models').exists()            # --print-commands 는 아무것도 꺼내 쓰지 않는다


@pytest.mark.parametrize('given,expected',[('0',1e9),('0.0',1e9),('3600',3600.0)])
def test_time_limit_zero_means_no_limit_for_mission_fsm(given,expected):
    pytest.importorskip('launch_ros')
    from launch import LaunchContext
    from launch.actions import OpaqueFunction
    spec=importlib.util.spec_from_file_location('nav_launch_t',ROOT/'int4/nav.launch.py')
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    ctx=LaunchContext()
    for arg in module.generate_launch_description().entities:
        if hasattr(arg,'default_value') and arg.default_value is not None:
            ctx.launch_configurations[arg.name]=''.join(s.perform(ctx) for s in arg.default_value)
    ctx.launch_configurations.update(time_limit=given,rosbridge='false',mission='true')
    opaque=next(e for e in module.generate_launch_description().entities if isinstance(e,OpaqueFunction))
    nodes=opaque.execute(ctx)
    fsm=next(n for n in nodes if getattr(n,'_Node__node_executable',None)=='mission_fsm')
    params=[p for p in fsm._Node__parameters if isinstance(p,dict)]
    values={str(k[0].perform(ctx)) if isinstance(k,tuple) else k:v for p in params for k,v in p.items()}
    limit=[v for k,v in values.items() if 'time_limit_s' in k][0]
    limit=float(''.join(s.perform(ctx) for s in limit)) if isinstance(limit,(list,tuple)) else float(limit.perform(ctx) if hasattr(limit,'perform') else limit)
    assert limit==expected


def test_negative_time_limit_rejected():
    with pytest.raises(SystemExit):
        load_run().main(['--log','/tmp/x','--time-limit','-1','--print-commands'])


def test_version2_defaults_without_any_option(monkeypatch):
    """옵션 없이: Nav2 + SCOPE + SLAM on + 병원 전체 + 시간 제한 없음 + YOLO recall 640 + 도메인 102"""
    module=load_run()
    args=module.argument_parser().parse_args(['--print-commands'])
    assert (args.explorer,args.slam,args.area,args.time_limit,args.yolo,args.imgsz)==('scope','on','full',0.0,'recall',640)
    assert Path(args.log).name.startswith('version2_') and Path(args.log).parent==Path.home()/'ares_logs'
    cmds=module.build_commands(args,ROOT,{})
    assert set(cmds)=={'sim','filter','mapper','inputs','nav','planner','controller','people','bridge','slam','web'}
    assert 'scope_explorer.py' in cmds['planner'] and 'nav2_path_follower.py' in cmds['controller']
    assert 'mode:=on' in cmds['slam'] and 'time_limit:=0.0' in cmds['nav']
    assert '--area full' in cmds['sim'] and '--no-fire' not in cmds['sim']
    assert 'go2_person_yolo11n_recall.pt --imgsz 640' in cmds['people']
    assert all("ROS_DOMAIN_ID=102" in c for c in cmds.values() if c.startswith(('source','unset')))
    assert all("ROS_DOMAIN_ID=105" in c for n,c in module.build_commands(args,ROOT,{'ROS_DOMAIN_ID':'105'}).items() if n!='web')
