#include <stdlib.h>
#include <string.h>
#include <vector>

#include "catch2/catch_amalgamated.hpp"

#include "DetourCommon.h"
#include "DetourTileCacheBuilder.h"

namespace
{
const int layerWidth = 64;
const int layerHeight = 20;
const int walkableClimb = 4;
const unsigned char lowHeight = 10;
const unsigned char highHeight = 50;

// A layer made of a lower floor (x = [0, 20)), a ramp (x = [20, 40)) and an upper floor (x = [40, 64)).
// When withPortals is set, the z-edges of the layer are portals to the neighbouring tiles.
struct RampLayer
{
	dtTileCacheLayerHeader header;
	std::vector<unsigned char> heights;
	std::vector<unsigned char> areas;
	std::vector<unsigned char> cons;
	std::vector<unsigned char> regs;
	dtTileCacheLayer layer;

	explicit RampLayer(const bool withPortals)
		: heights(layerWidth * layerHeight)
		, areas(layerWidth * layerHeight, DT_TILECACHE_WALKABLE_AREA)
		, cons(layerWidth * layerHeight, 0)
		, regs(layerWidth * layerHeight, 0xff)
	{
		memset(&header, 0, sizeof(header));
		header.magic = DT_TILECACHE_MAGIC;
		header.version = DT_TILECACHE_VERSION;
		header.width = (unsigned char)layerWidth;
		header.height = (unsigned char)layerHeight;
		header.maxx = (unsigned char)(layerWidth - 1);
		header.maxy = (unsigned char)(layerHeight - 1);

		for (int y = 0; y < layerHeight; ++y)
		{
			for (int x = 0; x < layerWidth; ++x)
			{
				unsigned char h = lowHeight;
				if (x >= 40)
					h = highHeight;
				else if (x >= 20)
					h = (unsigned char)(lowHeight + (x - 20) * (highHeight - lowHeight) / 20);
				heights[x + y * layerWidth] = h;
			}
		}

		const int offsetX[4] = { -1, 0, 1, 0 };
		const int offsetY[4] = { 0, 1, 0, -1 };
		for (int y = 0; y < layerHeight; ++y)
		{
			for (int x = 0; x < layerWidth; ++x)
			{
				unsigned char con = 0;
				unsigned char portal = 0;
				for (int dir = 0; dir < 4; ++dir)
				{
					const int nx = x + offsetX[dir];
					const int ny = y + offsetY[dir];
					if (nx >= 0 && ny >= 0 && nx < layerWidth && ny < layerHeight)
					{
						if (abs((int)heights[x + y * layerWidth] - (int)heights[nx + ny * layerWidth]) <= walkableClimb)
							con |= (unsigned char)(1 << dir);
					}
					else if (withPortals && (dir == 1 || dir == 3))
					{
						portal |= (unsigned char)(1 << dir);
					}
				}
				cons[x + y * layerWidth] = (unsigned char)(con | (portal << 4));
			}
		}

		layer.header = &header;
		layer.regCount = 0;
		layer.heights = heights.data();
		layer.areas = areas.data();
		layer.cons = cons.data();
		layer.regs = regs.data();
	}
};

bool hasMeshVertex(const dtTileCachePolyMesh& mesh, const int x, const int y, const int z)
{
	for (int i = 0; i < mesh.nverts; ++i)
	{
		const unsigned short* v = &mesh.verts[i * 3];
		// The change of slope lies between two cells, so allow the vertex to be on either side of it.
		if (abs((int)v[0] - x) <= 1 && v[2] == z && abs((int)v[1] - y) <= walkableClimb)
			return true;
	}
	return false;
}

struct Built
{
	dtTileCacheAlloc alloc;
	dtTileCacheContourSet* cset = nullptr;
	dtTileCachePolyMesh* mesh = nullptr;

	Built(RampLayer& ramp, const float maxHeightError)
	{
		REQUIRE(dtStatusSucceed(dtBuildTileCacheRegions(&alloc, ramp.layer, walkableClimb)));
		cset = dtAllocTileCacheContourSet(&alloc);
		REQUIRE(cset);
		REQUIRE(dtStatusSucceed(dtBuildTileCacheContours(&alloc, ramp.layer, walkableClimb, 1.3f, *cset, maxHeightError)));
		mesh = dtAllocTileCachePolyMesh(&alloc);
		REQUIRE(mesh);
		REQUIRE(dtStatusSucceed(dtBuildTileCachePolyMesh(&alloc, *cset, *mesh)));
	}

	~Built()
	{
		dtFreeTileCachePolyMesh(&alloc, mesh);
		dtFreeTileCacheContourSet(&alloc, cset);
	}
};
}

TEST_CASE("dtBuildTileCacheContours height tessellation", "[detourtilecache, contours]")
{
	SECTION("Without a height error, edges are simplified across changes of slope")
	{
		RampLayer ramp(false);
		Built built(ramp, 0.0f);
		REQUIRE(!hasMeshVertex(*built.mesh, 20, lowHeight, 0));
		REQUIRE(!hasMeshVertex(*built.mesh, 40, highHeight, 0));
	}

	SECTION("With a height error, wall edges keep the vertices at the change of slope")
	{
		RampLayer ramp(false);
		Built built(ramp, 2.0f);
		REQUIRE(hasMeshVertex(*built.mesh, 20, lowHeight, 0));
		REQUIRE(hasMeshVertex(*built.mesh, 40, highHeight, 0));
		REQUIRE(hasMeshVertex(*built.mesh, 20, lowHeight, layerHeight));
		REQUIRE(hasMeshVertex(*built.mesh, 40, highHeight, layerHeight));
	}

	SECTION("Without a height error, portal edges are simplified across changes of slope")
	{
		RampLayer ramp(true);
		Built built(ramp, 0.0f);
		REQUIRE(!hasMeshVertex(*built.mesh, 20, lowHeight, 0));
		REQUIRE(!hasMeshVertex(*built.mesh, 40, highHeight, 0));
	}

	SECTION("With a height error, portal edges keep the vertices at the change of slope")
	{
		RampLayer ramp(true);
		Built built(ramp, 2.0f);
		REQUIRE(hasMeshVertex(*built.mesh, 20, lowHeight, 0));
		REQUIRE(hasMeshVertex(*built.mesh, 40, highHeight, 0));
		REQUIRE(hasMeshVertex(*built.mesh, 20, lowHeight, layerHeight));
		REQUIRE(hasMeshVertex(*built.mesh, 40, highHeight, layerHeight));
	}
}
