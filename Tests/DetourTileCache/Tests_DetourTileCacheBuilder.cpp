#include <limits>
#include <string.h>

#include "DetourTileCacheBuilder.h"
#include "catch2/catch_amalgamated.hpp"

namespace {

struct TestLayer
{
	dtTileCacheLayerHeader header;
	unsigned char heights[64];
	unsigned char areas[64];
	unsigned char cons[64];
	dtTileCacheLayer layer;

	TestLayer()
	{
		memset(&header, 0, sizeof(header));
		header.width = 8;
		header.height = 8;
		memset(heights, 2, sizeof(heights));
		memset(areas, 0, sizeof(areas));
		memset(cons, 0, sizeof(cons));
		layer.header = &header;
		layer.heights = heights;
		layer.areas = areas;
		layer.cons = cons;
		layer.regs = 0;
		layer.regCount = 0;
	}

	int countArea(unsigned char areaId) const
	{
		int count = 0;
		for (int i = 0; i < 64; ++i)
		{
			if (areas[i] == areaId)
				++count;
		}
		return count;
	}
};

} // namespace

TEST_CASE("dtMarkCylinderArea bounds and parameter guards", "[detourTileCache]")
{
	const float orig[3] = { 0.0f, 0.0f, 0.0f };
	const float pos[3] = { 4.0f, 0.0f, 4.0f };
	const float nan = std::numeric_limits<float>::quiet_NaN();

#ifndef RC_FAST_MATH
	SECTION("Rejects non-positive or NaN cell size and cell height")
	{
		TestLayer tl;
		REQUIRE(dtStatusFailed(dtMarkCylinderArea(tl.layer, orig, 0.0f, 1.0f, pos, 2.0f, 4.0f, 7)));
		REQUIRE(dtStatusFailed(dtMarkCylinderArea(tl.layer, orig, -1.0f, 1.0f, pos, 2.0f, 4.0f, 7)));
		REQUIRE(dtStatusFailed(dtMarkCylinderArea(tl.layer, orig, 1.0f, 0.0f, pos, 2.0f, 4.0f, 7)));
		REQUIRE(dtStatusFailed(dtMarkCylinderArea(tl.layer, orig, nan, 1.0f, pos, 2.0f, 4.0f, 7)));
		REQUIRE(tl.countArea(7) == 0);
	}

	SECTION("Skips NaN bounds without writing cells")
	{
		TestLayer tl;
		const float nanPos[3] = { nan, 0.0f, 4.0f };
		REQUIRE(dtStatusSucceed(dtMarkCylinderArea(tl.layer, orig, 1.0f, 1.0f, nanPos, 2.0f, 4.0f, 7)));
		REQUIRE(dtStatusSucceed(dtMarkCylinderArea(tl.layer, orig, 1.0f, 1.0f, pos, nan, 4.0f, 7)));
		REQUIRE(tl.countArea(7) == 0);
	}
#else
	SECTION("Rejects non-positive cell size and cell height")
	{
		TestLayer tl;
		REQUIRE(dtStatusFailed(dtMarkCylinderArea(tl.layer, orig, 0.0f, 1.0f, pos, 2.0f, 4.0f, 7)));
		REQUIRE(dtStatusFailed(dtMarkCylinderArea(tl.layer, orig, -1.0f, 1.0f, pos, 2.0f, 4.0f, 7)));
		REQUIRE(dtStatusFailed(dtMarkCylinderArea(tl.layer, orig, 1.0f, 0.0f, pos, 2.0f, 4.0f, 7)));
		REQUIRE(tl.countArea(7) == 0);
	}
	(void)nan;
#endif

	SECTION("Clamps large finite bounds to the tile")
	{
		TestLayer tl;
		REQUIRE(dtStatusSucceed(dtMarkCylinderArea(tl.layer, orig, 1.0f, 1.0f, pos, 1e20f, 1e20f, 7)));
		REQUIRE(tl.countArea(7) == 64);
	}

	SECTION("Marks expected cells for normal cylinder")
	{
		TestLayer tl;
		const float center[3] = { 2.0f, 0.0f, 2.0f };
		REQUIRE(dtStatusSucceed(dtMarkCylinderArea(tl.layer, orig, 1.0f, 1.0f, center, 0.5f, 4.0f, 7)));
		REQUIRE(tl.countArea(7) == 4);
	}
}

TEST_CASE("dtMarkBoxArea bounds and parameter guards", "[detourTileCache]")
{
	const float orig[3] = { 0.0f, 0.0f, 0.0f };
#ifndef RC_FAST_MATH
	const float nan = std::numeric_limits<float>::quiet_NaN();
#else
	const float nan = 0.0f;
	(void)nan;
#endif

	SECTION("AABB overload rejects invalid cs/ch, skips NaN, and clamps large bounds")
	{
		const float bmin[3] = { 1.0f, 0.0f, 1.0f };
		const float bmax[3] = { 2.0f, 4.0f, 2.0f };
		const float nanMin[3] = { nan, 0.0f, 1.0f };
		const float hugeMin[3] = { -1e20f, -1e20f, -1e20f };
		const float hugeMax[3] = { 1e20f, 1e20f, 1e20f };

		TestLayer tl;
		REQUIRE(dtStatusFailed(dtMarkBoxArea(tl.layer, orig, 0.0f, 1.0f, bmin, bmax, 5)));
#ifndef RC_FAST_MATH
		REQUIRE(dtStatusSucceed(dtMarkBoxArea(tl.layer, orig, 1.0f, 1.0f, nanMin, bmax, 5)));
		REQUIRE(tl.countArea(5) == 0);
#else
		(void)nanMin;
#endif

		REQUIRE(dtStatusSucceed(dtMarkBoxArea(tl.layer, orig, 1.0f, 1.0f, hugeMin, hugeMax, 5)));
		REQUIRE(tl.countArea(5) == 64);

		TestLayer normal;
		REQUIRE(dtStatusSucceed(dtMarkBoxArea(normal.layer, orig, 1.0f, 1.0f, bmin, bmax, 5)));
		REQUIRE(normal.countArea(5) == 4);
	}

	SECTION("OBB overload skips NaN halfExtents[0], clamps large bounds, and marks normal box")
	{
		const float center[3] = { 4.0f, 2.0f, 4.0f };
		const float rotAux[2] = { 0.0f, 1.0f };
		const float nanHalf[3] = { nan, 4.0f, 2.0f };
		const float hugeHalf[3] = { 1e20f, 1e20f, 1e20f };
		const float smallHalf[3] = { 0.5f, 4.0f, 0.5f };

		TestLayer tl;
		REQUIRE(dtStatusFailed(dtMarkBoxArea(tl.layer, orig, 0.0f, 1.0f, center, smallHalf, rotAux, 6)));
#ifndef RC_FAST_MATH
		REQUIRE(dtStatusSucceed(dtMarkBoxArea(tl.layer, orig, 1.0f, 1.0f, center, nanHalf, rotAux, 6)));
		REQUIRE(tl.countArea(6) == 0);
#else
		(void)nanHalf;
#endif

		REQUIRE(dtStatusSucceed(dtMarkBoxArea(tl.layer, orig, 1.0f, 1.0f, center, hugeHalf, rotAux, 6)));
		REQUIRE(tl.countArea(6) == 64);

		TestLayer normal;
		REQUIRE(dtStatusSucceed(dtMarkBoxArea(normal.layer, orig, 1.0f, 1.0f, center, smallHalf, rotAux, 6)));
		REQUIRE(normal.countArea(6) == 1);
	}
}
