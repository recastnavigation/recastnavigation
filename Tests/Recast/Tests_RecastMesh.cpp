#include <math.h>

#include "catch2/catch_amalgamated.hpp"

#include "Recast.h"
#include "RecastAlloc.h"

namespace
{
// Returns the largest height of a polygon's vertex above or below the plane fitted to the polygon's vertices.
float maxPolyPlaneError(const rcPolyMesh& mesh, const int polyIndex)
{
	const unsigned short* poly = &mesh.polys[polyIndex * mesh.nvp * 2];
	int count = 0;
	while (count < mesh.nvp && poly[count] != RC_MESH_NULL_IDX)
		++count;
	float normal[3] = { 0.0f, 0.0f, 0.0f };
	float centroid[3] = { 0.0f, 0.0f, 0.0f };
	for (int i = 0; i < count; ++i)
	{
		const unsigned short* a = &mesh.verts[poly[i] * 3];
		const unsigned short* b = &mesh.verts[poly[(i + 1) % count] * 3];
		const float ax = a[0] * mesh.cs, ay = a[1] * mesh.ch, az = a[2] * mesh.cs;
		const float bx = b[0] * mesh.cs, by = b[1] * mesh.ch, bz = b[2] * mesh.cs;
		normal[0] += (ay - by) * (az + bz);
		normal[1] += (az - bz) * (ax + bx);
		normal[2] += (ax - bx) * (ay + by);
		centroid[0] += ax / count;
		centroid[1] += ay / count;
		centroid[2] += az / count;
	}
	float maxError = 0.0f;
	for (int i = 0; i < count; ++i)
	{
		const unsigned short* v = &mesh.verts[poly[i] * 3];
		const float d = normal[0] * (v[0] * mesh.cs - centroid[0]) + normal[1] * (v[1] * mesh.ch - centroid[1]) +
			normal[2] * (v[2] * mesh.cs - centroid[2]);
		maxError = rcMax(maxError, fabsf(d / normal[1]));
	}
	return maxError;
}

int polyVertexCount(const rcPolyMesh& mesh, const int polyIndex)
{
	const unsigned short* poly = &mesh.polys[polyIndex * mesh.nvp * 2];
	int count = 0;
	while (count < mesh.nvp && poly[count] != RC_MESH_NULL_IDX)
		++count;
	return count;
}

// Adds a square contour of 20 x 20 cells at x = [x0, x0 + 20], z = [0, 20], with the given corner heights in cells.
void addSquareContour(rcContourSet& cset, const int index, const int x0, const int heights[4])
{
	rcContour& cont = cset.conts[index];
	cont.nverts = 4;
	cont.verts = (int*)rcAlloc(sizeof(int) * 4 * 4, RC_ALLOC_PERM);
	cont.nrverts = 0;
	cont.rverts = NULL;
	cont.reg = (unsigned short)(index + 1);
	cont.area = RC_WALKABLE_AREA;
	const int corners[4][2] = { { x0, 0 }, { x0, 20 }, { x0 + 20, 20 }, { x0 + 20, 0 } };
	for (int i = 0; i < 4; ++i)
	{
		cont.verts[i * 4 + 0] = corners[i][0];
		cont.verts[i * 4 + 1] = heights[i];
		cont.verts[i * 4 + 2] = corners[i][1];
		cont.verts[i * 4 + 3] = 0;
	}
}

// Four squares side by side: flat, with one corner raised 0.5 m, tilted along x but exactly planar, and with one
// corner raised by a single cell height (0.1 m).
void buildSquares(rcContourSet& cset)
{
	cset.cs = 0.1f;
	cset.ch = 0.1f;
	cset.width = 110;
	cset.height = 20;
	cset.borderSize = 0;
	cset.maxError = 1.3f;
	const float bmin[3] = { 0.0f, 0.0f, 0.0f };
	const float bmax[3] = { 11.0f, 1.0f, 2.0f };
	rcVcopy(cset.bmin, bmin);
	rcVcopy(cset.bmax, bmax);
	cset.nconts = 4;
	cset.conts = (rcContour*)rcAlloc(sizeof(rcContour) * 4, RC_ALLOC_PERM);
	const int flat[4] = { 0, 0, 0, 0 };
	const int bent[4] = { 0, 0, 5, 0 };
	const int tilted[4] = { 0, 0, 5, 5 };
	const int slightlyBent[4] = { 0, 0, 1, 0 };
	addSquareContour(cset, 0, 0, flat);
	addSquareContour(cset, 1, 30, bent);
	addSquareContour(cset, 2, 60, tilted);
	addSquareContour(cset, 3, 90, slightlyBent);
}

int countPolysWithVerts(const rcPolyMesh& mesh, const int count)
{
	int result = 0;
	for (int i = 0; i < mesh.npolys; ++i)
		result += polyVertexCount(mesh, i) == count ? 1 : 0;
	return result;
}
}

TEST_CASE("rcBuildPolyMesh plane error limit", "[polymesh]")
{
	rcContext context;
	rcContourSet cset;
	buildSquares(cset);

	SECTION("Without a limit, every square is merged into one polygon, bent or not")
	{
		rcPolyMesh mesh;
		REQUIRE(rcBuildPolyMesh(&context, cset, 6, mesh));
		REQUIRE(mesh.npolys == 4);
		float worst = 0.0f;
		for (int i = 0; i < mesh.npolys; ++i)
			worst = rcMax(worst, maxPolyPlaneError(mesh, i));
		REQUIRE(worst > 0.1f);
	}

	SECTION("A negative limit builds the same mesh as no limit")
	{
		rcPolyMesh unlimited;
		REQUIRE(rcBuildPolyMesh(&context, cset, 6, unlimited));
		rcPolyMesh negative;
		REQUIRE(rcBuildPolyMesh(&context, cset, 6, -1.0f, negative));
		REQUIRE(negative.npolys == unlimited.npolys);
		REQUIRE(negative.nverts == unlimited.nverts);
		for (int i = 0; i < unlimited.npolys * unlimited.nvp * 2; ++i)
			REQUIRE(negative.polys[i] == unlimited.polys[i]);
	}

	SECTION("With a limit, the bent square stays two triangles and the others are merged")
	{
		const float maxPlaneError = 0.05f;
		rcPolyMesh mesh;
		REQUIRE(rcBuildPolyMesh(&context, cset, 6, maxPlaneError, mesh));
		REQUIRE(mesh.npolys == 5);
		REQUIRE(countPolysWithVerts(mesh, 4) == 3);
		for (int i = 0; i < mesh.npolys; ++i)
			REQUIRE(maxPolyPlaneError(mesh, i) <= maxPlaneError);
	}

	SECTION("With a limit of zero, only exactly planar squares are merged")
	{
		rcPolyMesh mesh;
		REQUIRE(rcBuildPolyMesh(&context, cset, 6, 0.0f, mesh));
		REQUIRE(mesh.npolys == 6);
		REQUIRE(countPolysWithVerts(mesh, 4) == 2);
		for (int i = 0; i < mesh.npolys; ++i)
			REQUIRE(maxPolyPlaneError(mesh, i) <= 1e-5f);
	}
}
