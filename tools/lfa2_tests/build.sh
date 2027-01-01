#!/usr/bin/env bash
# Build the native modules that the tests need: build.sh TREE VENV. Linux PC only, writes only inside TREE.
set -euo pipefail
T=$(realpath "$1"); V=$(realpath "$2"); B="$T/.lfa2_build"; mkdir -p "$B/inc/json11"; cd "$T"
export PATH="$V/bin:$PATH" PYTHONPATH="$T:$T/opendbc_repo" B
SITE=$(python -c 'import sysconfig; print(sysconfig.get_path("purelib"))')
PYI=$(python -c 'import sysconfig; print(sysconfig.get_path("include"))')
NPI=$(python -c 'import numpy; print(numpy.get_include())')
cp "$SITE/json11/install/include/json11/json11.hpp" "$B/inc/json11/"

mkdir -p openpilot/cereal/gen/cpp
capnp compile --src-prefix=openpilot/cereal --src-prefix=opendbc_repo/opendbc/car --import-path=opendbc_repo/opendbc/car \
  openpilot/cereal/{log,deprecated,custom}.capnp opendbc_repo/opendbc/car/car.capnp -oc++:openpilot/cereal/gen/cpp/
python openpilot/cereal/services.py > openpilot/cereal/services.h
python opendbc_repo/opendbc/dbc/generator/generator.py
scons -s -f tools/native_cpu/SConstruct -j"$(nproc)"
(cd opendbc_repo/opendbc/safety && gcc -shared -fPIC -nostdlib -fno-builtin -std=gnu11 -Wno-pointer-to-int-cast -I. -Iboard \
  tests/libsafety/safety.c -o tests/libsafety/libsafety.so)

export F="-std=c++17 -O1 -fPIC -w -I$B/inc -Iopenpilot -I. -Iopenpilot/cereal/gen/cpp -Imsgq_repo -Imsgq_repo/msgq -Irednose_repo -Irednose_repo/rednose -I$PYI -I$NPI"
cc() { g++ $F -x c++ -c "$1" -o "$B/$(basename "${1%.*}").o"; }   # log.capnp.c++ -> log.capnp.o
pyx() { cython -3 --cplus -I . -I msgq_repo "$1" -o "$B/$(basename "${1%.*}").cpp" && cc "$B/$(basename "${1%.*}").cpp"; }
export -f cc pyx
L=openpilot/system/loggerd
{
  printf 'cc %s\n' openpilot/common/{params,swaglog,util,ratekeeper}.cc openpilot/cereal/messaging/socketmaster.cc \
    openpilot/cereal/gen/cpp/{log,car,custom,deprecated}.capnp.c++ msgq_repo/msgq/{ipc,event,impl_msgq,impl_fake,msgq}.cc \
    msgq_repo/msgq/visionipc/{visionipc,visionipc_server,visionipc_client,visionbuf}.cc rednose_repo/rednose/helpers/{ekf_load,ekf_sym}.cc \
    $L/{logger,zstd_writer,video_writer,loggerd,encoderd,bootlog}.cc $L/encoder/{encoder,v4l_encoder,cluster_h264_encoder,jpeg_encoder,ffmpeg_encoder}.cc
  printf 'pyx %s\n' openpilot/common/params_pyx.pyx msgq_repo/msgq/ipc_pyx.pyx msgq_repo/msgq/visionipc/visionipc_pyx.pyx \
    rednose_repo/rednose/helpers/ekf_sym_pyx.pyx
} | xargs -P"$(nproc)" -I{} bash -c '{}'

o() { for n in "$@"; do echo "$B/$n.o"; done; }
MSGQ=$(o ipc event impl_msgq impl_fake msgq); VIPC=$(o visionipc visionipc_server visionipc_client visionbuf)
COMMON="$(o params swaglog util) $SITE/json11/install/lib/libjson11.a -lzmq"
g++ -shared $(o params_pyx) $COMMON -o openpilot/common/params_pyx.so
g++ -shared $(o ipc_pyx) $MSGQ -lpthread -o msgq_repo/msgq/ipc_pyx.so
g++ -shared $(o visionipc_pyx) $VIPC $MSGQ -lpthread -o msgq_repo/msgq/visionipc/visionipc_pyx.so
g++ -shared $(o ekf_sym_pyx ekf_sym ekf_load) -ldl -o rednose_repo/rednose/helpers/ekf_sym_pyx.so
for p in loggerd encoderd bootlog; do
  g++ $(o $p logger zstd_writer video_writer encoder v4l_encoder cluster_h264_encoder jpeg_encoder ffmpeg_encoder ratekeeper socketmaster \
    log.capnp car.capnp custom.capnp deprecated.capnp) $VIPC $MSGQ $COMMON -lcapnp -lkj -lavformat -lavcodec -lavutil -lswresample \
    -lyuv -ljpeg -lzstd -lz -lbz2 -lpthread -lm -o $L/$p
done

G=openpilot/selfdrive/locationd/models/generated; mkdir -p $G
for k in pose car; do
  python openpilot/selfdrive/locationd/models/${k}_kf.py $k $G
  g++ -std=c++17 -O1 -fPIC -shared -w -Irednose_repo -I. $G/$k.cpp -o $G/lib$k.so
done

# speed and lane planners (acados)
A="$SITE/acados"; g=c_generated_code
I="-I$A/install/include -I$A/install/include/acados -I$A/install/include/blasfeo/include -I$A/install/include/hpipm/include -I$A/install/include/qpOASES_e -I$g"
R="-Wl,--disable-new-dtags -Wl,-rpath,\$ORIGIN"   # as in SConscript: also finds the libraries behind libacados
for m in long:longitudinal lat:lateral; do
  k=${m%%:*}; cd "$T/openpilot/selfdrive/controls/lib/${m#*:}_mpc_lib"
  ACADOS_SOURCE_DIR="$A/install" ACADOS_PYTHON_INTERFACE_PATH="$A/acados_template" TERA_PATH="$A/install/bin/t_renderer" \
    LD_LIBRARY_PATH="$A/install/lib" python -W ignore ${k}_mpc.py > /dev/null
  cp "$A"/install/lib/*.so* $g/
  gcc -shared -fPIC -O2 -w -DACADOS_WITH_QPOASES $I $g/acados_solver_$k.c $g/${k}_model/${k}_expl_{ode_fun,vde_forw}.c \
    $(ls $g/${k}_cost/*_fun.c $g/${k}_cost/*_jac_ut_xt.c $g/${k}_cost/*_hess.c $g/${k}_constraints/${k}_constr_h_fun{,_jac_uxt_zt}.c 2> /dev/null) \
    -L$g -lacados -lhpipm -lblasfeo -lqpOASES_e -lm $R -o $g/libacados_ocp_solver_$k.so
  cython -3 -o $g/acados_ocp_solver_pyx.c -I $g -I "$A/acados_template/c_templates_tera" -I "$A/acados_template" "$A/acados_template/acados_ocp_solver_pyx.pyx"
  gcc -shared -fPIC -O2 -w $I -I"$PYI" -I"$NPI" $g/acados_ocp_solver_pyx.c -L$g -lacados_ocp_solver_$k -lacados $R -o $g/acados_ocp_solver_pyx.so
done
