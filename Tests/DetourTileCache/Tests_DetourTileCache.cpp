#include "DetourNavMesh.h"
#include "DetourTileCache.h"
#include "catch2/catch_amalgamated.hpp"

TEST_CASE("Obstacle requests complete without touching any tiles", "[DetourTileCache]")
{
	dtTileCacheParams params = {};
	params.cs = params.ch = 1.0f;
	params.width = params.height = 8;
	params.maxTiles = 4;
	params.maxObstacles = 1;

	dtTileCache cache;
	dtNavMesh navMesh;
	REQUIRE(dtStatusSucceed(cache.init(&params, nullptr, nullptr, nullptr)));

	const float pos[] = { 4.0f, 0.0f, 4.0f };
	dtObstacleRef ref;
	REQUIRE(dtStatusSucceed(cache.addObstacle(pos, 1.0f, 2.0f, &ref)));

	bool upToDate = false;
	REQUIRE(dtStatusSucceed(cache.update(0.0f, &navMesh, &upToDate)));
	CHECK(upToDate);
	REQUIRE(cache.getObstacleByRef(ref) != nullptr);
	CHECK(cache.getObstacleByRef(ref)->state == DT_OBSTACLE_PROCESSED);

	REQUIRE(dtStatusSucceed(cache.removeObstacle(ref)));
	upToDate = false;
	REQUIRE(dtStatusSucceed(cache.update(0.0f, &navMesh, &upToDate)));
	CHECK(upToDate);
	CHECK(cache.getObstacleByRef(ref) == nullptr);

	dtObstacleRef next;
	REQUIRE(dtStatusSucceed(cache.addObstacle(pos, 1.0f, 2.0f, &next)));
	CHECK(next != ref);
}
