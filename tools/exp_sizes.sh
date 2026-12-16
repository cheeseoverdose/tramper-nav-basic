#!/bin/sh
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 The Tramper Nav Basic Authors
# Experiment (branch exp/services-size only): the DM-32UV image's size with each network service on, night2's Home
# off, and P25 / NXDN off, each from the default configuration. "SIZE <name> ok <bytes> <FLASH line> <RAM line>", or
# "SIZE <name> FAIL" with the linker's overflow
b=dm32
j=$(nproc)
mkdir -p build
measure() {
	name=$1
	shift
	dir=build/t-$name
	if make BOARD=$b BUILD=$dir -j"$j" "$@" > build/$name.log 2>&1; then
		bin=$(ls $dir/rfoundry_*.bin | head -1)
		echo "SIZE $name ok $(wc -c < "$bin") [$(grep -E '^ *FLASH:' build/$name.log | head -1)] [$(grep -E '^ *RAM:' build/$name.log | head -1)]"
	else
		echo "SIZE $name FAIL $(grep -o 'overflowed by [0-9]* bytes' build/$name.log | head -2 | tr '\n' ' ')"
		grep -E 'error|overflow|warning' build/$name.log | head -6
	fi
	[ "$name" = base ] || rm -rf "$dir"
}
TCP0="CONFIG_NET_HTTP=n CONFIG_NET_HTTP_GZIP=n CONFIG_NET_WEBCTL=n CONFIG_NET_RIGCTL=n CONFIG_NET_KISS=n CONFIG_NET_APRSIS=n"
measure base
measure home_off CONFIG_HOME_PANEL=n
measure tcp CONFIG_NET_TCP=y $TCP0
measure web CONFIG_NET_TCP=y $TCP0 CONFIG_NET_HTTP=y CONFIG_NET_HTTP_GZIP=y CONFIG_NET_WEBCTL=y
measure rigctl CONFIG_NET_TCP=y $TCP0 CONFIG_NET_RIGCTL=y
measure kiss CONFIG_NET_TCP=y $TCP0 CONFIG_NET_KISS=y
measure tcp3 CONFIG_NET_TCP=y $TCP0 CONFIG_NET_HTTP=y CONFIG_NET_HTTP_GZIP=y CONFIG_NET_WEBCTL=y CONFIG_NET_RIGCTL=y \
	CONFIG_NET_KISS=y
measure tftp CONFIG_TFTP=y CONFIG_TFTP_IDDB=y
measure snmp CONFIG_SNMP=y
measure all5 CONFIG_NET_TCP=y $TCP0 CONFIG_NET_HTTP=y CONFIG_NET_HTTP_GZIP=y CONFIG_NET_WEBCTL=y CONFIG_NET_RIGCTL=y \
	CONFIG_NET_KISS=y CONFIG_TFTP=y CONFIG_TFTP_IDDB=y CONFIG_SNMP=y
measure p25trunk_off CONFIG_P25_TRUNK=n
measure nxdn_off CONFIG_NXDN=n
measure p25_off CONFIG_P25=n CONFIG_P25_TRUNK=n
# night2's theme outside its Home: the functions of its own, from the default image
cross=$(make -s BOARD=$b print-vars VARS=CROSS | sed 's/^CROSS=//')
echo "NM-BEGIN"
"${cross}nm" -S --size-sort build/t-base/*.elf | grep -i -E 'corner|scan|night|shown|pal_|focus|theme|accent|title' | tail -40
echo "NM-END"
