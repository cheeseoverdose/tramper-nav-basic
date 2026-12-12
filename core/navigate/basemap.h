// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The Tramper Nav Basic Authors
// The navigation map's built-in basemap (docs/spec/navigate.md 7): an overview map of one region (lines, named
// points, spot heights) that tools/gen_basemap.py packs into a blob in the program flash, read in place.
// Nothing is copied: the readers walk the blob and hand each feature in a box to a callback. Built with
// CONFIG_NAV_BASEMAP.
#ifndef NAV_BASEMAP_H
#define NAV_BASEMAP_H

#include <stdint.h>
#include <stdbool.h>
#include "config.h"

// A line's kind (BM_TRACK: walking). BM_EDGE: the region's edge, where the map's data ends, and where the tracks' reach
// cuts a river's area, never drawn. The coast, the lakes and the edges are closed rings, and water is inside an odd
// number of them. BM_HUNT: the hunting areas' rings, apart: inside an odd number of them is a hunting area
enum { BM_COAST, BM_LAKE, BM_RIVER, BM_ROAD_MAJOR, BM_ROAD, BM_TRACK, BM_EDGE, BM_HUNT };
#define BM_KIND(k)	(1u << (k))	// basemap_lines' kinds
#define BM_KINDS_ALL	0xFFu
// A point's kind (BM_SPOT: a height with no name; a bridge and a walkwire have none either)
enum { BM_TOWN, BM_PEAK, BM_HUT, BM_SPOT, BM_BRIDGE, BM_WALKWIRE };
#define BM_CLASS_MAX	3	// a feature's class: the closest zoom it needs, 0 (always) to 3

// The blob (core/navigate/basemap_data.c, generated)
extern const uint8_t nav_basemap[];
extern const uint32_t nav_basemap_size;

// An extent, 1e-7 degree
typedef struct {
	int32_t lat0, lon0, lat1, lon1;
} bm_box_t;

// The blob is there and whole enough to read (its header); and the extent of its coordinates
bool basemap_ok(void);

// The blob has hunting areas (BM_HUNT lines)
bool basemap_has_areas(void);

// Each line of class <= max_cls and of the kinds asked for (BM_KIND bits) with a part in box, a vertex a call (first:
// the line's first vertex), until fn returns false. The lines come by class, so the coarser ones first
typedef bool (*bm_vertex_fn)(uint8_t kind, bool first, int32_t lat, int32_t lon, void *ctx);
void basemap_lines(const bm_box_t *box, uint8_t max_cls, uint8_t kinds, bm_vertex_fn fn, void *ctx);

typedef struct {
	uint8_t kind, cls;
	int32_t lat, lon;
	uint16_t height;	// a peak's or a spot height's, meters (a spot's to 10 m)
	const char *name;	// in the blob ("" for a spot height)
} bm_point_t;
// Each point of class <= max_cls in box, the more important first, then the spot heights (classes 2 and 3), until fn
// returns false
typedef bool (*bm_point_fn)(const bm_point_t *p, void *ctx);
void basemap_points(const bm_box_t *box, uint8_t max_cls, bm_point_fn fn, void *ctx);

#endif
