#!/bin/bash
# license:BSD-3-Clause
#
# Build QEMU (../qemu, next to this MAME tree) as one static archive for the Pinesy binary.
#
# Configures QEMU out of tree in build/qemu, builds qemu-system-arm, and
# turns its link command into:
#   build/qemu/libqemu-pinesy.a  every object of qemu-system-arm except
#                                system/main.c; linked force-loaded, so the
#                                linker keeps QEMU's constructor-registered
#                                machines and devices
#   build/qemu/libqemu-pinesy-deps.a  the static libraries from the same link
#                                (libqemuutil.a, libfdt.a), linked normally;
#                                libqemuutil.a holds QEMU's stubs, which
#                                clash with the real code if force-loaded
#   build/qemu/link-flags.txt    the -L, -l, -framework, rpath and shared
#                                library arguments from the same link
#   build/qemu/stamp             the submodule commit these were built from
#
# Does nothing when the stamp matches the submodule commit and the outputs
# exist. Links nothing itself. bash 3.2 and BSD tools.
#
# For Windows, everything goes to build-win/qemu: in an MSYS2 UCRT64
# shell, and, with QEMU_CROSS_PREFIX set (x86_64-w64-mingw32-), as a
# cross-build with MinGW-w64.

set -e
set -f

MAME_DIR=$(cd "$(dirname "$0")/.." && pwd)
SRC=$MAME_DIR/../qemu
CROSS=${QEMU_CROSS_PREFIX:-}
WINDOWS=
if [ -n "$CROSS" ]; then
	WINDOWS=1
fi
case "$(uname -s)" in
	MINGW*) WINDOWS=1 ;;
esac
OUT=$MAME_DIR/build/qemu
EXE=
if [ -n "$WINDOWS" ]; then
	OUT=$MAME_DIR/build-win/qemu
	EXE=.exe
fi
LIB=$OUT/libqemu-pinesy.a
DEPS=$OUT/libqemu-pinesy-deps.a
FLAGS=$OUT/link-flags.txt
STAMP=$OUT/stamp

if [ ! -f "$SRC/configure" ]; then
	echo "build-qemu: $SRC is empty; run: git submodule update --init qemu (in the pinesy repo)" >&2
	exit 1
fi

# A copy of the tree without git (as a Flatpak build gets) has no commit;
# its stamp is "unversioned".
if [ -e "$SRC/.git" ]; then
	COMMIT=$(git -C "$SRC" rev-parse HEAD)
else
	COMMIT=unversioned
fi
if [ -f "$STAMP" ] && [ -f "$LIB" ] && [ -f "$DEPS" ] && [ -f "$FLAGS" ] &&
   [ "$(cat "$STAMP")" = "$COMMIT" ]; then
	exit 0
fi

echo "build-qemu: building QEMU $COMMIT in $OUT"
mkdir -p "$OUT"
cd "$OUT"

if [ ! -f build.ninja ]; then
	# on Linux the objects go into libmame_pinesy.so, so they must be PIC
	extra=()
	if [ -n "$CROSS" ]; then
		extra=(--cross-prefix="$CROSS")
	elif [ -z "$WINDOWS" ]; then
		case "$(uname -s)" in
			Darwin) ;;
			*) extra=(--extra-cflags=-fPIC --disable-pie) ;;
		esac
	fi
	"$SRC/configure" \
		"${extra[@]}" \
		--target-list=arm-softmmu \
		--without-default-features \
		--disable-docs \
		--disable-tools \
		--disable-guest-agent
fi

# On macOS the executable is linked as qemu-system-arm-unsigned and then
# signed into qemu-system-arm.
TARGET=qemu-system-arm$EXE
if ninja -t targets all | grep -q '^qemu-system-arm-unsigned:'; then
	TARGET=qemu-system-arm-unsigned
fi

# The link may go through a response file (cc @qemu-system-arm.rsp, as
# meson writes it on Linux). Ninja deletes that file unless asked to keep
# it, so relink once if it is missing.
ninja -d keeprsp qemu-system-arm$EXE
LINE=$(ninja -t commands "$TARGET" | tail -n 1)
case "$LINE" in
	*" @"*)
		RSP=${LINE##* @}
		if [ ! -f "$RSP" ]; then
			rm -f "$TARGET"
			ninja -d keeprsp qemu-system-arm$EXE
		fi
		LINE="${LINE% @*} $(cat "$RSP")"
		;;
esac

OBJS=()
LIBS=()
FLAGLIST=()
first=1
skip_next=0
framework_next=0
for t in $LINE; do
	t=${t#\"}                                          # meson on Windows quotes
	t=${t%\"}                                          # some arguments
	if [ $first = 1 ]; then first=0; continue; fi      # the compiler driver
	if [ $skip_next = 1 ]; then skip_next=0; continue; fi
	if [ $framework_next = 1 ]; then
		FLAGLIST+=("-framework $t"); framework_next=0; continue
	fi
	case "$t" in
		-o) skip_next=1 ;;
		*system_main.c.o|*system_main.c.obj) ;;       # QEMU's main()
		*.o|*.obj) OBJS+=("$t") ;;
		*.dll.a) FLAGLIST+=("$t") ;;                  # a Windows DLL's import library
		*.a) LIBS+=("$t") ;;
		-framework) framework_next=1 ;;
		-l*|-L*|-Wl,-rpath,*|-pthread) FLAGLIST+=("$t") ;;
		*.dylib|*.so|*.so.*) FLAGLIST+=("$t") ;;
		*) ;;                                         # options for QEMU's own executable
	esac
done

if [ ${#OBJS[@]} = 0 ]; then
	echo "build-qemu: no objects found in the link command of $TARGET" >&2
	exit 1
fi

rm -f "$LIB" "$DEPS"
case "$(uname -s)" in
	Darwin)
		libtool -static -no_warning_for_no_symbols -o "$LIB" "${OBJS[@]}"
		libtool -static -no_warning_for_no_symbols -o "$DEPS" "${LIBS[@]}"
		;;
	*)
		# the names in ar's script are relative: MSYS2 does not turn its
		# own paths into Windows ones there
		{
			echo "CREATE ${LIB##*/}"
			for o in "${OBJS[@]}"; do echo "ADDMOD $o"; done
			echo "SAVE"
			echo "END"
		} | "${CROSS}ar" -M
		{
			echo "CREATE ${DEPS##*/}"
			for l in "${LIBS[@]}"; do echo "ADDLIB $l"; done
			echo "SAVE"
			echo "END"
		} | "${CROSS}ar" -M
		;;
esac

: > "$FLAGS"
for f in "${FLAGLIST[@]}"; do echo "$f" >> "$FLAGS"; done

echo "$COMMIT" > "$STAMP"
echo "build-qemu: wrote $LIB (${#OBJS[@]} objects), $DEPS (${#LIBS[@]} libraries), $FLAGS"
