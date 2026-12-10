// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The Tramper Nav Basic Authors
// The navigation map's built-in basemap (docs/spec/navigate.md 7): an overview map of one region (lines, named
// points, spot heights, a grid of height bands) that tools/gen_basemap.py packs into a blob in the program flash, read
// in place.
// Nothing is copied: the readers walk the blob and hand each feature in a box to a callback. Built with
// CONFIG_NAV_BASEMAP.
#ifndef NAV_BASEMAP_H
#define NAV_BASEMAP_H

#include <stdint.h>
#include <stdbool.h>
#include "config.h"

enum { BM_COAST, BM_LAKE, BM_RIVER, BM_ROAD_MAJOR, BM_ROAD, BM_TRACK };	// a line's kind (BM_TRACK: walking)
enum { BM_TOWN, BM_PEAK, BM_HUT, BM_SPOT };			// a point's kind (BM_SPOT: a height with no name)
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

// Each line of class <= max_cls with a part in box, a vertex a call (first: the line's first vertex), until fn returns
// false. The lines come by class, so the coarser ones first
typedef bool (*bm_vertex_fn)(uint8_t kind, bool first, int32_t lat, int32_t lon, void *ctx);
void basemap_lines(const bm_box_t *box, uint8_t max_cls, bm_vertex_fn fn, void *ctx);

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

// The height grid: false when the blob has none
typedef struct {
	uint16_t cols, rows;
	int32_t lat0, lon0;		// its south-west corner
	int32_t cell_lat, cell_lon;	// a cell, 1e-7 degree
	uint8_t bands;			// bands 1 .. bands - 1 on land (up to 7), 0 the sea
} bm_grid_t;
bool basemap_grid(bm_grid_t *out);
// Cell (col, row)'s band (row 0 the southernmost), 0 off the grid. Fast along a row: it keeps its place in two rows
uint8_t basemap_band(int32_t col, int32_t row);
// The height (meters) band 1 .. bands - 1 starts at (band 1: 0)
uint16_t basemap_band_floor(uint8_t band);

#endif
