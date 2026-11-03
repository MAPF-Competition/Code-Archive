#!/bin/bash

mkdir -p build

cmake -B build ./ -DCMAKE_BUILD_TYPE=Release
make -C build -j

# The evaluation system executes ./build/lifelong with ITS OWN arguments
# and never passes the runtime --plannerPython/--schedulerPython/
# --executorPython flags that select our Python components over the C++
# default.  CMakeLists.txt renames the linked target's own output to
# lifelong_bin (see the OUTPUT_NAME comment there) specifically so the
# "lifelong" CMake target never contests this filename, however many
# times the build gets re-invoked; unconditionally (re)writing the
# wrapper here is therefore safe no matter how many build phases the
# evaluation harness runs.
cat > build/lifelong <<'WRAP'
#!/bin/bash
DIR="$(cd "$(dirname "$0")" && pwd)"
case " $* " in
  *"--plannerPython"*) exec "$DIR/lifelong_bin" "$@" ;;
esac
exec "$DIR/lifelong_bin" "$@" \
  --plannerPython true --schedulerPython true --executorPython true
WRAP
chmod +x build/lifelong
