// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The Tramper Nav Basic Authors
// The calculator's profile described for the Pi's settings page (docs/spec/ballistics.md 4.1), as JSON on stdout, from
// the tables the radio uses (ui_ball_describe in core/ui/ui_ballistics.c). Built as the radio ships the calculator (no
// range simulator, no shotgun); the release carries its output in its pi-tools archive:
//
//   ./ballProfile > ballistics-profile.json
#include <stdio.h>
#include <stdbool.h>

bool ui_ball_describe(FILE *f);

int main(void)
{
	if (!ui_ball_describe(stdout)) {
		fprintf(stderr, "ballProfile: a profile value has no key (bp_keys in core/ui/ui_ballistics.c)\n");
		return 1;
	}
	return 0;
}
