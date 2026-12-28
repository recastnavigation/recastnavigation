#include <string>
#include <vector>

#include "catch2/catch_amalgamated.hpp"

#include "Recast.h"

namespace
{
/// Builds a triangle mesh from a flat map with one character per cell. '.' is walkable, '#' is not.
void buildTriangleMesh(rcContext& context, const std::vector<std::string>& map, float maxSimplificationError, rcPolyMesh& mesh)
{
	const int width = (int)map[0].size();
	const int height = (int)map.size();
	const float bmin[3] = { 0, 0, 0 };
	const float bmax[3] = { (float)width, 10, (float)height };

	rcHeightfield heightfield;
	REQUIRE(rcCreateHeightfield(&context, heightfield, width, height, bmin, bmax, 1, 1));
	for (int z = 0; z < height; ++z)
	{
		for (int x = 0; x < width; ++x)
		{
			if (map[z][x] == '.')
			{
				REQUIRE(rcAddSpan(&context, heightfield, x, z, 0, 1, RC_WALKABLE_AREA, 1));
			}
		}
	}

	rcCompactHeightfield compactHeightfield;
	REQUIRE(rcBuildCompactHeightfield(&context, 3, 0, heightfield, compactHeightfield));
	REQUIRE(rcBuildLayerRegions(&context, compactHeightfield, 0, 0));

	rcContourSet contourSet;
	REQUIRE(rcBuildContours(&context, compactHeightfield, maxSimplificationError, 0, contourSet));
	REQUIRE(rcBuildPolyMesh(&context, contourSet, 3, mesh));
}

/// Checks that no triangle is reversed and that the triangles cover the expected area without overlaps.
void checkTriangles(const rcPolyMesh& mesh, int expectedArea)
{
	int numReversed = 0;
	int doubledArea = 0;
	for (int i = 0; i < mesh.npolys; ++i)
	{
		const unsigned short* triangle = &mesh.polys[i * 2 * mesh.nvp];
		const unsigned short* a = &mesh.verts[triangle[0] * 3];
		const unsigned short* b = &mesh.verts[triangle[1] * 3];
		const unsigned short* c = &mesh.verts[triangle[2] * 3];
		const int cross = (b[0] - a[0]) * (c[2] - a[2]) - (c[0] - a[0]) * (b[2] - a[2]);
		if (cross > 0)
		{
			++numReversed;
		}
		doubledArea += rcAbs(cross);
	}

	CHECK(numReversed == 0);
	CHECK(doubledArea == expectedArea * 2);
}
}

TEST_CASE("rcBuildPolyMesh", "[recast, mesh]")
{
	rcContext context(false);
	rcPolyMesh mesh;

	SECTION("Triangles do not cover a hole")
	{
		const std::vector<std::string> map = {
			"#####################....#####################",
			"#################............#################",
			"#############....................#############",
			"##########..........................##########",
			"######..................................######",
			"##.........................####.............##",
			"##.........................####.............##",
			"######.....................####.........######",
			"##########.................####.....##########",
			"#############....................#############",
			"#################............#################",
			"#####################....#####################",
		};

		buildTriangleMesh(context, map, 2.1f, mesh);

		// The outline has an area of 256 and the hole has an area of 4 * 4.
		checkTriangles(mesh, 256 - 16);
	}

	SECTION("Triangles are not reversed when there are two holes")
	{
		std::vector<std::string> map(32, std::string(32, '.'));
		for (int z = 0; z < 2; ++z)
		{
			for (int x = 0; x < 2; ++x)
			{
				map[1 + z][5 + x] = '#';
				map[13 + z][21 + x] = '#';
			}
		}

		buildTriangleMesh(context, map, 0.1f, mesh);

		// Each hole has an area of 2 * 2.
		checkTriangles(mesh, 32 * 32 - 2 * 4);
	}
}
