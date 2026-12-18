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
    spec=importlib.util.spec_from_file_location('run_no_side_effects',ROOT/'integration/run.py')
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    return module


def original(path):
    directory=os.environ.get('ARES_NAV2_BASE_DIR')
    if directory:
        return (Path(directory)/path).read_text()
    return subprocess.check_output(['git','show',f'0c9571e0d5b76458c7e8dd5b92b4c7a4b4f0ea68:{path}'],cwd=ROOT,text=True)


def configs(namespace):
    text=(ROOT/'integration/config/nav2_integration.yaml').read_text()
    base=yaml.safe_load(text.replace('{ns}',namespace).replace('{bt_xml}','/unchanged/nav_bt.xml'))
    override=yaml.safe_load((ROOT/'integration/config/nav2_robot1.yaml').read_text())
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
@pytest.mark.parametrize('drive',['nav2','dwa'])
def test_process_graph_launches_nav2_in_explore_and_full(stack,shadow,drive):
    module=load_run()
    args=module.argument_parser().parse_args(['--log','/tmp/a b','--stack',stack,'--drive',drive,
            '--slam','shadow' if shadow else 'off','--sim','--headless --lidar1=ray --lidar2 ray'])
    cmds=module.build_commands(args,ROOT,{})
    if stack!='sim' and drive=='nav2':
        assert 'nav2_path_follower.py' in cmds['controller']
        assert 'go2_local_controller' not in str(cmds)
        assert 'cmd_vel_explore' not in str(cmds)
        assert '--params-file' in cmds['planner']
    if stack!='sim' and drive=='dwa':          # 탐색 걷기만 Nav2 적용 전 방식. 복귀 · 비켜서기 · 보급로봇용 Nav2 는 그대로 뜬다
        assert 'dwa_nodes.py controller' in cmds['controller'] and '/cmd_vel:=/robot1/cmd_vel_explore' in cmds['controller']
        assert '--params-file' not in cmds['planner'] and '--explore-drive dwa' in cmds['bridge']
    if stack!='sim':
        assert 'nav2_inputs.py' in cmds['inputs']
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
    assert 'dwa_nodes.py controller' in capsys.readouterr().out
    assert module.main(['--log',str(logs),'--print-commands','--drive','nav2'])==0
    assert not logs.exists()
    assert 'nav2_path_follower.py' in capsys.readouterr().out


def test_paths_and_environment_are_shell_quoted():
    module=load_run();args=module.argument_parser().parse_args(['--log','/tmp/log;echo BAD'])
    cmds=module.build_commands(args,Path('/tmp/repo with spaces'),{'YOLO_PY':'/tmp/python;echo BAD',
        'YOLO_WEIGHTS':'/tmp/weights with spaces.pt','ROS_DOMAIN_ID':'77;echo BAD'})
    assert "'/tmp/python;echo BAD'" in cmds['people']
    assert "ROS_DOMAIN_ID='77;echo BAD'" in cmds['mapper']
    assert "'/tmp/repo with spaces/integration/nav.launch.py'" in cmds['nav']


def test_navigation_clients_are_not_blindly_restarted():
    assert {'controller','bridge','planner','nav','inputs','sim'}.issubset(load_run().CRITICAL)


def methods(source,class_name):
    tree=ast.parse(source)
    cls=next(n for n in ast.walk(tree) if isinstance(n,ast.ClassDef) and n.name==class_name)
    return {n.name:ast.dump(n,include_attributes=False) for n in cls.body if isinstance(n,ast.FunctionDef)}


@pytest.mark.parametrize('name',['fit','aside','on_people'])          # relay_map: 웹(/map_ui) 전용, on_state/send_people: 요구조자 순번(cand_seq) 적용
def test_mission_specific_policy_is_unchanged(name):
    before=methods(original('int4/mission_bridge.py'),'Bridge')
    after=methods((ROOT/'integration/mission_bridge.py').read_text(),'Bridge')
    assert before[name]==after[name]


def test_camera_patrol_selection_is_unchanged():
    before=methods(original('int4/t1_nodes.py'),'Planner')
    after=methods((ROOT/'integration/t1_nodes.py').read_text(),'Planner')
    assert before['_extract_patrol_points']==after['_extract_patrol_points']


def test_no_custom_path_algorithm_or_velocity_controller_in_new_runtime():
    source=(ROOT/'integration/t1_nodes.py').read_text()
    assert 'M.astar_2d =' not in source and 'import go2_local_controller' not in source
    planner=(ROOT/'integration/nav2_planning.py').read_text()
    assert 'astar_2d(' not in planner and 'dilate_mask(' not in planner
    for name in ('nav2_path_follower.py','nav2_planning.py','nav2_inputs.py'):
        assert 'create_publisher(Twist' not in (ROOT/'integration'/name).read_text()
    bridge=(ROOT/'integration/mission_bridge.py').read_text()          # 몸 빼기는 --explore-drive dwa 탐색 중에만
    assert bridge.count('self.unstick()')==1 and 'if dwa_explore and self.xy and self.peer_ok():\n                self.unstick()' in bridge


def test_every_new_python_source_compiles():
    for p in (ROOT/'integration').glob('*.py'):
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
    spec=importlib.util.spec_from_file_location('check_runtime',ROOT/'integration/check_nav2_runtime.py')
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    (tmp_path/'plugin.xml').write_text('<class_libraries><library><class name="alias" type="pkg::Class"/></library></class_libraries>')
    (tmp_path/'invalid.xml').write_text('<invalid')
    assert module.declared_plugins(tmp_path)=={'alias','pkg::Class'}
    source=(ROOT/'integration/check_nav2_runtime.py').read_text()
    assert 'send_goal_async' not in source and 'rclpy.init(' not in source


def test_full_area_sets_bounds_for_every_ros_process_and_ray_lidars():
    module=load_run()
    part=module.build_commands(module.argument_parser().parse_args(['--log','/tmp/x','--area','part']),ROOT,{})
    full=module.build_commands(module.argument_parser().parse_args(['--log','/tmp/x','--area','full']),ROOT,{})
    assert not any('INTEGRATION_BOUNDS' in c for c in part.values()) and '--area' not in part['sim']
    for name,cmd in full.items():
        if name not in ('sim','web'):
            assert 'INTEGRATION_BOUNDS=-48.2,26.8,-4.2,36.8 INTEGRATION_MAP=-52,30,-8,40' in cmd,name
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
    base=module.build_commands(module.argument_parser().parse_args(['--log','/tmp/x','--yolo','base','--imgsz','416','--no-thermal-gate']),ROOT,{})
    assert f"--weights {ROOT/'isaac_sim/models/yolo11n.pt'} --imgsz 416" in base['people']
    args=module.argument_parser().parse_args(['--log','/tmp/x','--yolo','recall','--imgsz','640','--print-commands','--no-thermal-gate'])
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
    spec=importlib.util.spec_from_file_location('nav_launch_t',ROOT/'integration/nav.launch.py')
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
    gate=args.thermal_gate         # 기본 켬 (E47). 열화상 자세 가중치가 없는 PC 에서는 저절로 꺼진다
    assert set(cmds)=={'sim','filter','mapper','inputs','nav','planner','controller','people','bridge','slam','web'} | ({'thermal','camera_views'} if gate else set())
    # 탐색 중 걷기는 Nav2 적용 전 방식 (main 135d138): 원본 SCOPE 탐색기 + DWA 컨트롤러 → /robot1/cmd_vel_explore
    assert args.drive=='dwa'
    assert 'scope_explorer_dwa.py' in cmds['planner'] and 'nav2_migration.yaml' not in cmds['planner']
    assert 'dwa_nodes.py controller' in cmds['controller'] and '/cmd_vel:=/robot1/cmd_vel_explore' in cmds['controller']
    assert '--explore-drive dwa' in cmds['bridge']
    assert 'mode:=on' in cmds['slam'] and 'time_limit:=0.0' in cmds['nav']
    assert '--area full' in cmds['sim'] and '--no-fire' not in cmds['sim']
    assert 'go2_person_yolo11n_recall.pt '+('--thermal-gate 29.0 36.0 0.1 ' if gate else '')+'--imgsz 640' in cmds['people']
    assert all("ROS_DOMAIN_ID=102" in c for c in cmds.values() if c.startswith(('source','unset')))
    assert all("ROS_DOMAIN_ID=105" in c for n,c in module.build_commands(args,ROOT,{'ROS_DOMAIN_ID':'105'}).items() if n!='web')


def test_drive_nav2_keeps_nav2_exploration():
    """--drive nav2: 탐색도 Nav2 (SCOPE 목표 → ComputePathToPose, nav2_path_follower)"""
    module=load_run()
    args=module.argument_parser().parse_args(['--print-commands','--drive','nav2'])
    cmds=module.build_commands(args,ROOT,{})
    assert 'scope_explorer.py' in cmds['planner'] and 'scope_explorer_dwa.py' not in cmds['planner']
    assert 'nav2_path_follower.py' in cmds['controller'] and '--explore-drive nav2' in cmds['bridge']
    legacy=module.build_commands(module.argument_parser().parse_args(['--print-commands','--drive','nav2','--explorer','legacy']),ROOT,{})
    assert 't1_nodes.py planner' in legacy['planner']


def test_drive_dwa_legacy_explorer_uses_pre_nav2_planner():
    module=load_run()
    cmds=module.build_commands(module.argument_parser().parse_args(['--print-commands','--explorer','legacy']),ROOT,{})
    assert 'dwa_nodes.py planner' in cmds['planner'] and 'dwa_nodes.py controller' in cmds['controller']


def test_dwa_files_are_pre_nav2_main_copies():
    """dwa_nodes.py · scope_explorer_dwa.py 는 Nav2 적용 전 main 의 파일에 머리말만 더한 것 (Nav2 를 부르지 않는다)"""
    for name in ('dwa_nodes.py','scope_explorer_dwa.py'):
        src=(ROOT/'integration'/name).read_text()
        assert 'nav2_planning' not in src and 'Nav2Planning' not in src and 'explore_enable' in src
    assert 'import go2_local_controller as M' in (ROOT/'integration/dwa_nodes.py').read_text()


def test_screens_are_default_and_headless_turns_them_off():
    """기본: Isaac Sim 창 + RViz + 웹 브라우저. --headless 면 셋 다 없음"""
    module=load_run()
    args=module.argument_parser().parse_args(['--print-commands'])
    assert not args.headless and '--headless' not in module.build_commands(args,ROOT,{})['sim']
    gui=module.gui_commands(args,ROOT,{'DISPLAY':':1','ROS_DOMAIN_ID':'104','WEB_PORT':'5180'})
    assert 'rviz2 -d' in gui['rviz'] and 'version2.rviz' in gui['rviz'] and 'ROS_DOMAIN_ID=104' in gui['rviz']
    assert (ROOT/'integration/config/version2.rviz').is_file()
    assert gui['browser']=='xdg-open http://localhost:5180/'
    off=module.argument_parser().parse_args(['--print-commands','--headless'])
    assert module.build_commands(off,ROOT,{})['sim'].count('--headless')==1
    assert module.gui_commands(off,ROOT,{'DISPLAY':':1'})=={}
    old=module.argument_parser().parse_args(['--print-commands','--sim','--headless --no-fire'])
    assert module.gui_commands(old,ROOT,{'DISPLAY':':1'})=={}
    assert module.gui_commands(args,ROOT,{})=={}                       # 화면 (DISPLAY) 이 없으면 띄우지 않는다
    sim_only=module.argument_parser().parse_args(['--print-commands','--stack','sim'])
    assert module.gui_commands(sim_only,ROOT,{'DISPLAY':':1'})=={}
    explore=module.argument_parser().parse_args(['--print-commands','--stack','explore'])
    assert set(module.gui_commands(explore,ROOT,{'DISPLAY':':1'}))=={'rviz'}


def test_camera_follows_scout_by_default():
    module=load_run()
    sim=module.build_commands(module.argument_parser().parse_args(['--print-commands']),ROOT,{})['sim']
    assert '--view robot1' in sim
    sim=module.build_commands(module.argument_parser().parse_args(['--print-commands','--sim','--view split']),ROOT,{})['sim']
    assert '--view split' in sim and '--view robot1' not in sim


GOLDEN=ROOT/'tests/integration/golden_commands_4dfd885.json'


def test_run_commands_unchanged_since_4dfd885():
    """명령을 integration/stack_cmds.py 로 옮긴 뒤에도 run.py 가 만드는 명령이 4dfd885 (옮기기 전) 와 글자 하나까지 같다 (조합 16가지).
    version3 는 DWA 기본 (반폭 0.25, 깊이 기억 8 s, 큰 회전 멈춤) 만 바뀌었으므로 version2 값 (--dwa-half-width 0.33 --dwa-depth-memory 0 --no-dwa-turn-stop --no-step-layer --no-step-dwa) 을 주면 같다"""
    import json
    module=load_run();env={'DISPLAY':':1'}
    for case in json.load(open(GOLDEN)):
        args=module.argument_parser().parse_args(['--log','/LOG','--print-commands','--dwa-half-width','0.33','--dwa-depth-memory','0','--no-dwa-turn-stop','--no-step-layer','--no-step-dwa',*case['argv']])
        got={**module.build_commands(args,Path('/REPO'),env),**module.gui_commands(args,Path('/REPO'),env)}
        assert {k:v.replace(str(Path.home()),'~HOME') for k,v in got.items()}==case['commands'],case['argv']


def test_people_value_may_start_with_minus():
    """사람 자리 첫 숫자가 음수여도 (--people "-42.4,...") 바로 꺼지지 않는다 (12/15 밤샘 때 6번 실패)."""
    module=load_run()
    ppl='-42.4,20.1,94,stand;-17.2,11.7,292,prone'
    for argv in (['--people',ppl], ['--people='+ppl]):
        args=module.argument_parser().parse_args(['--print-commands',*argv])
        assert args.people==ppl
        sim=module.build_commands(args,ROOT,{})['sim']
        assert ppl in sim


def test_step_layer_option_sets_mapper_env_only():
    """--step-layer: 매퍼에만 INTEGRATION_STEP=1. version3 기본 켬, --no-step-layer 면 꺼짐 (다른 명령은 그대로). --step-dwa 는 끄고 본다."""
    module=load_run()
    off=module.build_commands(module.argument_parser().parse_args(['--print-commands','--no-step-layer','--no-step-dwa']),ROOT,{})
    on=module.build_commands(module.argument_parser().parse_args(['--print-commands','--no-step-dwa']),ROOT,{})
    assert on==module.build_commands(module.argument_parser().parse_args(['--print-commands','--step-layer','--no-step-dwa']),ROOT,{})
    assert 'INTEGRATION_STEP' not in off['mapper']
    assert 'INTEGRATION_STEP=1 && exec ' in on['mapper']
    assert {k:v for k,v in on.items() if k!='mapper'}=={k:v for k,v in off.items() if k!='mapper'}


def test_step_layer_frame_rule():
    """E39 안 B: 바닥 위 0.15 m 막대 · 받침은 딛을 수 없음, 평지 · 0.08 m 판 · 경사 (0.05 m / 0.3 m) 는 딛을 수 있음, 2 m 밖 점은 버림."""
    import sys, numpy as np
    sys.path.insert(0,str(ROOT/'integration'))
    import step_layer as S
    H=np.zeros((60,60),np.float32); H[20:22,5:55]=0.15; H[40:50,40:50]=0.08; H[5:15,30:36]=np.linspace(0,0.05,6)
    yy,xx=np.mgrid[0:60,0:60]; gx=np.repeat(xx.ravel(),2); gy=np.repeat(yy.ravel(),2); z=np.repeat(H.ravel(),2)
    sy,sx,oy,ox=S.frame_step_cells(gx,gy,z,np.zeros_like(z))
    got=np.zeros(H.shape,bool); got[sy,sx]=True
    assert got[20:22,8:52].all()
    assert not got[:18].any() and not got[24:].any()
    assert len(oy)==60*60-got.sum()
    sy,sx,oy,ox=S.frame_step_cells(gx,gy,z,np.full_like(z,2.5))
    assert len(sy)==0 and len(oy)==0
    assert S.HIT<S.OCC<=2*S.HIT          # 한 장으로는 막히지 않고 두 장이면 막힌다


def test_step_dwa_option_needs_step_layer():
    """--step-dwa: --step-layer 와 함께일 때만 매퍼 INTEGRATION_STEP_PUB=1, 컨트롤러 INTEGRATION_STEP_DWA=1. version3 기본 둘 다 켬, --no-step-layer / --no-step-dwa 로 끔."""
    module=load_run()
    cmd=lambda *a: module.build_commands(module.argument_parser().parse_args(['--print-commands',*a]),ROOT,{})
    off,alone,both=cmd('--no-step-layer','--no-step-dwa'),cmd('--no-step-layer'),cmd()
    assert both==cmd('--step-layer','--step-dwa')
    assert 'INTEGRATION_STEP_DWA' not in off['controller'] and 'INTEGRATION_STEP_PUB' not in off['mapper']
    assert alone==off
    assert 'INTEGRATION_STEP=1 INTEGRATION_STEP_PUB=1 && exec ' in both['mapper']
    assert ' INTEGRATION_STEP_DWA=1 ' in both['controller']


def test_step_src_option_adds_floor_rays():
    """--step-src ray|both: 매퍼 INTEGRATION_STEP_SRC, 시뮬 --step-rays. depth (기본) 는 이전과 같다. --step-layer 없이는 아무것도 바꾸지 않는다."""
    module=load_run()
    cmd=lambda *a: module.build_commands(module.argument_parser().parse_args(['--print-commands',*a]),ROOT,{})
    base,dep,ray,both,alone=cmd('--step-layer'),cmd('--step-layer','--step-src','depth'),cmd('--step-layer','--step-src','ray'),cmd('--step-layer','--step-src','both'),cmd('--no-step-layer','--step-src','ray')
    assert dep==base and alone==cmd('--no-step-layer')
    assert 'INTEGRATION_STEP_SRC' not in base['mapper'] and '--step-rays' not in base['sim']
    assert 'INTEGRATION_STEP=1 INTEGRATION_STEP_PUB=1 INTEGRATION_STEP_SRC=ray && exec ' in ray['mapper'] and '--step-rays' in ray['sim']
    assert 'INTEGRATION_STEP_SRC=both' in both['mapper'] and '--step-rays' in both['sim']


def test_floor_ray_rings_cover_thin_bar():
    """아래로 기울인 줄: 0.3~2.5 m, 이웃 줄 바닥 간격 ≤ 막대 폭 + 두께 × r / h, 가로 1° 는 2.5 m 에서 6 cm 보다 좁다."""
    import math, sys
    sys.path.insert(0,str(ROOT/'integration')); import step_layer as S
    r,deg=S.floor_ray_rings()
    assert abs(r[0]-0.30)<1e-9 and abs(r[-1]-2.5)<1e-9 and len(r)<=20
    assert all(b-a<=S.BAR_W+S.BAR_T*a/S.RAY_H+1e-9 for a,b in zip(r,r[1:]))
    assert 2.5*2*math.pi/S.RAY_AZ<S.BAR_W
    assert all(abs(math.degrees(math.atan2(S.RAY_H,x))-d)<1e-6 for x,d in zip(r,deg))


def test_width_options_default_unchanged():
    """--astar-lethal / --astar-ceil / --dwa-half-width: 기본은 이전과 같은 명령. 켜면 ROS 공통 환경변수 · 컨트롤러 ARES_DWA."""
    import json, shlex
    module=load_run()
    cmd=lambda *a: module.build_commands(module.argument_parser().parse_args(['--print-commands','--drive','dwa',*a]),ROOT,{})
    base=cmd(); on=cmd('--astar-lethal','0.33','--astar-ceil','--dwa-half-width','0.28','--dwa-depth-memory','0')
    assert all('INTEGRATION_ASTAR' not in v for v in base.values() if isinstance(v,str))
    b=base['controller'].split('ARES_DWA=')[1].split(' && exec ')[0]; assert json.loads(shlex.split(b)[0])=={'half_width':0.25,'depth_memory':8.0,'turn_stop':True}   # version3 기본
    assert 'INTEGRATION_ASTAR_LETHAL=0.33 INTEGRATION_ASTAR_CEIL=1' in on['planner'] and 'INTEGRATION_ASTAR_LETHAL=0.33' in on['controller']
    v=on['controller'].split('ARES_DWA=')[1].split(' && exec ')[0]; assert json.loads(shlex.split(v)[0])=={'half_width':0.28,'turn_stop':True}


def test_lethal_cells_floor_and_ceil():
    """원래는 버림 (0.28 → 5칸), 올림이면 6칸. 0.25 · 0.30 · 0.33 처럼 나누어떨어지는 값은 소수 오차로 한 칸 덜 되지 않는다."""
    import importlib, sys
    sys.path.insert(0,str(ROOT/'isaac_sim'/'scripts'))
    try: M=importlib.import_module('go2_global_planner')
    except ImportError: import pytest; pytest.skip('rclpy 없음')
    f=M.lethal_cells
    assert [f(x,0.05) for x in (0.25,0.28,0.30,0.33)]==[5,5,6,6]
    assert [f(x,0.05,True) for x in (0.25,0.28,0.30,0.33)]==[5,6,6,7]


def test_dwa_low_cost_prefers_flat_ground():
    """--dwa-low-cost: 매퍼는 주변보다 0.05~0.12 m 높은 칸의 높이를 함께 내고, DWA 는 발 닿는 띠 (0.25 m) 가 그 위를 지나는 길이 × 무게만큼 깎는다.
    막힘이 아니라 비용 (최대 1.2 m × 무게 6 < 막힘 10). 기본 끔이면 명령이 이전과 같다."""
    import json, shlex, sys, numpy as np
    sys.path.insert(0,str(ROOT/'integration')); import step_layer as S
    # 매퍼: 0.08 m 판은 딛을 수 있지만 낮은 칸 (자기 칸 − 둘레 하위 5% 가 0.05 넘음), 평지는 0
    H=np.zeros((40,40),np.float32); H[18:22,18:22]=0.08
    yy,xx=np.mgrid[0:40,0:40]; gx=np.repeat(xx.ravel(),2); gy=np.repeat(yy.ravel(),2); z=np.repeat(H.ravel(),2)
    sy,sx,oy,ox,rise=S.frame_step_cells(gx,gy,z,np.zeros_like(z),with_rise=True)
    assert len(sy)==0 and len(rise)==len(oy)==40*40
    low=np.zeros(H.shape,bool); low[oy[rise>S.LOW_RISE],ox[rise>S.LOW_RISE]]=True
    assert low[18:22,18:22].any() and not low[:15].any() and not low[25:].any()
    # DWA: 앞 0.6 m 의 받침 끝 (0.1 × 0.2 m, 높이 0.09 m). 똑바로는 비용, 옆 (40°) 은 띠 밖이라 0
    bar=np.array([[x,y,0.09] for x in (0.575,0.625) for y in np.arange(-0.1,0.11,0.05)],np.float32)
    a=np.deg2rad([0.0,40.0,-40.0])
    c=S.low_cost(np.cos(a),np.sin(a),bar)
    assert abs(c[0]-2*0.05*0.09/0.12)<1e-5 and c[1]==0 and c[2]==0
    assert S.low_cost(np.cos(a),np.sin(a),np.zeros((0,3))).tolist()==[0,0,0]
    full=np.array([[x,y,0.12] for x in np.arange(0,1.3,0.05) for y in np.arange(-0.2,0.21,0.05)],np.float32)
    assert S.low_cost([1.0],[0.0],full)[0]<=1.2+1e-6 and 1.2*6<10
    # 옵션: 기본 끔, --step-layer --step-dwa 와 함께일 때만 매퍼 INTEGRATION_STEP_LOW=1 · 컨트롤러 ARES_DWA low_cost
    module=load_run()
    cmd=lambda *a: module.build_commands(module.argument_parser().parse_args(['--print-commands',*a]),ROOT,{})
    sd=('--step-layer','--step-dwa')
    assert cmd(*sd)==cmd(*sd,'--dwa-low-cost','0') and cmd('--no-step-layer','--dwa-low-cost','3')==cmd('--no-step-layer') and cmd()==cmd(*sd)
    on=cmd(*sd,'--dwa-low-cost','3')
    assert 'INTEGRATION_STEP=1 INTEGRATION_STEP_PUB=1 INTEGRATION_STEP_LOW=1 && exec ' in on['mapper']
    v=on['controller'].split('ARES_DWA=')[1].split(' && exec ')[0]; assert json.loads(shlex.split(v)[0])=={'half_width':0.25,'depth_memory':8.0,'low_cost':3.0,'turn_stop':True}


def test_dwa_turn_stop_only_for_big_turn_near_obstacle():
    """--dwa-turn-stop (E44, version3 기본 켬): 60° 넘게 돌고 몸 앞 0.45 m (옆 0.25 m) 안에 점이 있을 때만 전진 0. --no-dwa-turn-stop 이면 끔."""
    import json, math, shlex, sys
    sys.path.insert(0,str(ROOT/'integration')); import dwa_rules as D
    shelf=[[0.31,0.0],[0.31,0.10]]          # 머리 앞 선반 (E43: 몸 중심에서 0.31 m)
    assert D.turn_stop(math.radians(90),shelf) and D.turn_stop(math.radians(-70),shelf)
    assert not D.turn_stop(math.radians(45),shelf)                       # 작은 회전은 그대로 걷는다
    assert not D.turn_stop(math.radians(90),[[0.60,0.0],[0.3,0.4],[-0.3,0.0]])   # 멀거나 옆 · 뒤의 점은 상관없음
    assert not D.turn_stop(math.radians(90),[])
    module=load_run()
    cmd=lambda *a: module.build_commands(module.argument_parser().parse_args(['--print-commands',*a]),ROOT,{})
    dwa=lambda c: json.loads(shlex.split(c['controller'].split('ARES_DWA=')[1].split(' && exec ')[0])[0])
    base=cmd(); on=cmd('--dwa-turn-stop'); off=cmd('--no-dwa-turn-stop')
    assert base==on and dwa(base)=={'half_width':0.25,'depth_memory':8.0,'turn_stop':True}          # 기본 켬
    assert dwa(off)=={'half_width':0.25,'depth_memory':8.0}                                       # 끄면 이전 version3 와 같음
    assert {k:v for k,v in base.items() if k!='controller'}=={k:v for k,v in off.items() if k!='controller'}
    assert 'turn_stop' not in cmd('--no-dwa-turn-stop','--dwa-half-width','0.33','--dwa-depth-memory','0')['controller']   # version2 와 같은 명령
