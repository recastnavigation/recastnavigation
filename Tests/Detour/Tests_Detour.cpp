#include "DetourCommon.h"
#include "DetourNavMeshBuilder.h"
#include "DetourNavMeshQuery.h"
#include "catch2/catch_amalgamated.hpp"

TEST_CASE("dtRandomPointInConvexPoly")
{
	SECTION("Properly works when the argument 's' is 1.0f")
	{
		const float pts[] = {
			0, 0, 0,
			0, 0, 1,
			1, 0, 0,
		};
		const int npts = 3;
		float areas[6];
		float out[3];

		dtRandomPointInConvexPoly(pts, npts, areas, 0.0f, 1.0f, out);
		REQUIRE(out[0] == Catch::Approx(0));
		REQUIRE(out[1] == Catch::Approx(0));
		REQUIRE(out[2] == Catch::Approx(1));

		dtRandomPointInConvexPoly(pts, npts, areas, 0.5f, 1.0f, out);
		REQUIRE(out[0] == Catch::Approx(1.0f / 2));
		REQUIRE(out[1] == Catch::Approx(0));
		REQUIRE(out[2] == Catch::Approx(1.0f / 2));

		dtRandomPointInConvexPoly(pts, npts, areas, 1.0f, 1.0f, out);
		REQUIRE(out[0] == Catch::Approx(1));
		REQUIRE(out[1] == Catch::Approx(0));
		REQUIRE(out[2] == Catch::Approx(0));
	}
}

namespace
{
dtPolyRef addMovementTile(dtNavMesh& nav, int tileY, unsigned short width, float z, unsigned short flags)
{
	const unsigned short verts[] = {0, 0, 0, 0, 0, 10, width, 0, 10, width, 0, 0};
	const unsigned short wall = 0x800f;
	const unsigned short polys[] = {
		0, 1, 2, 3, wall,
		tileY == 0 ? static_cast<unsigned short>(0x8001) : wall, wall,
		tileY == 1 ? static_cast<unsigned short>(0x8003) : wall
	};
	const unsigned char area = 0;
	dtNavMeshCreateParams params = {};
	params.verts = verts;
	params.vertCount = 4;
	params.polys = polys;
	params.polyFlags = &flags;
	params.polyAreas = &area;
	params.polyCount = 1;
	params.nvp = 4;
	params.tileY = tileY;
	params.bmin[2] = z;
	params.bmax[0] = 10;
	params.bmax[1] = 1;
	params.bmax[2] = z + 10;
	params.cs = 1;
	params.ch = 1;
	params.walkableClimb = 1;

	unsigned char* data = nullptr;
	int size = 0;
	REQUIRE(dtCreateNavMeshData(&params, &data, &size));
	dtTileRef tile = 0;
	REQUIRE(dtStatusSucceed(nav.addTile(data, size, DT_TILE_FREE_DATA, 0, &tile)));
	return nav.getPolyRefBase(nav.getTileByRef(tile));
}
}

TEST_CASE("moveAlongSurface stays local at tile borders", "[moveAlongSurface]")
{
	dtNavMeshParams params = {};
	params.tileWidth = 10;
	params.tileHeight = 10;
	params.maxTiles = 2;
	params.maxPolys = 1;
	dtNavMesh nav;
	REQUIRE(dtStatusSucceed(nav.init(&params)));
	const dtPolyRef first = addMovementTile(nav, 0, 10, 0, 1);
	dtNavMeshQuery query;
	REQUIRE(dtStatusSucceed(query.init(&nav, 64)));
	dtQueryFilter filter;

	float start[] = {5, 0, 9.875f};
	float end[] = {5, 0, 10.125f};
	dtPolyRef last = first;
	float expectedZ = 10;
	int expectedCount = 1;

	SECTION("The target is outside the connected part of a border")
	{
		addMovementTile(nav, 1, 3, 10, 1);
	}
	SECTION("The target is in a small gap between connected tiles")
	{
		addMovementTile(nav, 1, 10, 10 + 1.0f / 1024, 1);
		end[2] = 10 + 1.0f / 4096;
	}
	SECTION("The target is across the connected part of a border")
	{
		last = addMovementTile(nav, 1, 3, 10, 1);
		start[0] = end[0] = 2;
		expectedZ = end[2];
		expectedCount = 2;
	}
	SECTION("The neighbour fails the filter")
	{
		addMovementTile(nav, 1, 10, 10, 2);
		filter.setExcludeFlags(2);
	}
	SECTION("The border has no neighbour")
	{
	}

	float result[3];
	dtPolyRef visited[3] = {};
	int count = 0;
	REQUIRE(dtStatusSucceed(query.moveAlongSurface(first, start, end, &filter, result, visited, &count, 3)));
	CHECK(result[0] == start[0]);
	CHECK(result[1] == start[1]);
	CHECK(result[2] == expectedZ);
	CHECK(count == expectedCount);
	CHECK(visited[0] == first);
	CHECK(visited[expectedCount - 1] == last);
}
