#!/usr/bin/env bash
# pxr 가 필요한 테스트를 Isaac Sim 5.1 의 python 으로 돌린다 (SimulationApp 없이 USD 라이브러리만).
S=${ISAACSIM_DIR:-$HOME/isaacsim}
E=$S/extscache
LIBS=$(ls -d $E/omni.usd.libs-*); PHYSX=$(ls -d $E/omni.usd.schema.physx-*)
export PYTHONPATH=$LIBS:$PHYSX:$PYTHONPATH
export LD_LIBRARY_PATH=$LIBS/bin:$PHYSX/bin:$LD_LIBRARY_PATH
export PXR_PLUGINPATH_NAME=$(ls -d $PHYSX/plugins/*/resources | tr "\n" ":")$PXR_PLUGINPATH_NAME
# Isaac python 에는 pytest 가 없어서 시스템 pytest (순수 python) 만 링크해서 쓴다
PT=${XDG_CACHE_HOME:-$HOME/.cache}/ares_pytest_py311; mkdir -p "$PT"
for m in pytest _pytest pluggy iniconfig packaging py.py; do
  [ -e "/usr/lib/python3/dist-packages/$m" ] && ln -sfn "/usr/lib/python3/dist-packages/$m" "$PT/$m"
done
export PYTHONPATH=$PYTHONPATH:$PT
cd "$(dirname "$0")" && exec "$S/kit/python/bin/python3" -m pytest -q test_friction_utils.py test_physx_match.py "$@"
