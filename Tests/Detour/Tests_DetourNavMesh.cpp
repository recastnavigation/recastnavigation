#include <cstring>

#include "DetourNavMesh.h"
#include "DetourNavMeshBuilder.h"
#include "DetourNavMeshQuery.h"
#include "catch2/catch_amalgamated.hpp"

namespace
{
	const float tileSize = 10.0f;
	const float cellSize = 0.5f;
	const float cellHeight = 0.5f;

	// Builds one tile containing a flat square floor at y = 0 and, optionally, an off-mesh connection.
	unsigned char* buildFloorTile(int tileX, bool buildBvTree, const float* offMeshConVerts, int* dataSize)
	{
		const unsigned short cells = (unsigned short)(tileSize / cellSize);
		unsigned short verts[] = {
			0, 0, 0,
			0, 0, cells,
			cells, 0, cells,
			cells, 0, 0,
		};
		const unsigned short NUL = 0xffff;
		unsigned short polys[] = {
			0, 1, 2, 3, NUL, NUL,
			NUL, NUL, NUL, NUL, NUL, NUL,
		};
		unsigned short polyFlags[] = { 1 };
		unsigned char polyAreas[] = { 0 };

		float offMeshConRad[] = { 0.5f };
		unsigned short offMeshConFlags[] = { 1 };
		unsigned char offMeshConAreas[] = { 0 };
		unsigned char offMeshConDir[] = { 0 };
		unsigned int offMeshConUserID[] = { 0 };

		dtNavMeshCreateParams params;
		memset(&params, 0, sizeof(params));
		params.verts = verts;
		params.vertCount = 4;
		params.polys = polys;
		params.polyFlags = polyFlags;
		params.polyAreas = polyAreas;
		params.polyCount = 1;
		params.nvp = 6;
		if (offMeshConVerts)
		{
			params.offMeshConVerts = offMeshConVerts;
			params.offMeshConRad = offMeshConRad;
			params.offMeshConFlags = offMeshConFlags;
			params.offMeshConAreas = offMeshConAreas;
			params.offMeshConDir = offMeshConDir;
			params.offMeshConUserID = offMeshConUserID;
			params.offMeshConCount = 1;
		}
		params.walkableHeight = 2.0f;
		params.walkableRadius = 0.5f;
		params.walkableClimb = 0.9f;
		params.tileX = tileX;
		params.tileY = 0;
		params.tileLayer = 0;
		params.bmin[0] = tileX * tileSize;
		params.bmin[1] = 0.0f;
		params.bmin[2] = 0.0f;
		params.bmax[0] = (tileX + 1) * tileSize;
		// The tile is no higher than its floor, as tight as the bounds dtTileCache gives a layer.
		params.bmax[1] = 0.0f;
		params.bmax[2] = tileSize;
		params.cs = cellSize;
		params.ch = cellHeight;
		params.buildBvTree = buildBvTree;

		unsigned char* data = 0;
		REQUIRE(dtCreateNavMeshData(&params, &data, dataSize));
		return data;
	}

	dtNavMesh* allocTiledNavMesh()
	{
		dtNavMeshParams params;
		memset(&params, 0, sizeof(params));
		params.tileWidth = tileSize;
		params.tileHeight = tileSize;
		params.maxTiles = 4;
		params.maxPolys = 4;

		dtNavMesh* navMesh = dtAllocNavMesh();
		REQUIRE(navMesh);
		REQUIRE(dtStatusSucceed(navMesh->init(&params)));
		return navMesh;
	}

	void addTile(dtNavMesh* navMesh, unsigned char* data, int dataSize)
	{
		REQUIRE(dtStatusSucceed(navMesh->addTile(data, dataSize, DT_TILE_FREE_DATA, 0, 0)));
	}
}

TEST_CASE("dtNavMeshQuery::queryPolygons")
{
	const bool buildBvTree = GENERATE(true, false);
	CAPTURE(buildBvTree);

	dtNavMesh* navMesh = allocTiledNavMesh();
	int dataSize = 0;
	unsigned char* data = buildFloorTile(0, buildBvTree, 0, &dataSize);
	addTile(navMesh, data, dataSize);

	dtNavMeshQuery* query = dtAllocNavMeshQuery();
	REQUIRE(query);
	REQUIRE(dtStatusSucceed(query->init(navMesh, 64)));
	dtQueryFilter filter;
	const float halfExtents[] = { 2.0f, 2.0f, 2.0f };
	dtPolyRef polys[8];
	int polyCount = 0;

	SECTION("Finds the floor with a box around it")
	{
		const float center[] = { 5.0f, 0.5f, 5.0f };
		REQUIRE(dtStatusSucceed(query->queryPolygons(center, halfExtents, &filter, polys, &polyCount, 8)));
		REQUIRE(polyCount == 1);
	}

	SECTION("Finds nothing with a box above the tile")
	{
		const float center[] = { 5.0f, 30.0f, 5.0f };
		REQUIRE(dtStatusSucceed(query->queryPolygons(center, halfExtents, &filter, polys, &polyCount, 8)));
		REQUIRE(polyCount == 0);
	}

	SECTION("Finds nothing with a box below the tile")
	{
		const float center[] = { 5.0f, -30.0f, 5.0f };
		REQUIRE(dtStatusSucceed(query->queryPolygons(center, halfExtents, &filter, polys, &polyCount, 8)));
		REQUIRE(polyCount == 0);
	}

	SECTION("findNearestPoly finds nothing from high above the tile")
	{
		const float center[] = { 5.0f, 30.0f, 5.0f };
		dtPolyRef ref = 0;
		float nearestPt[3];
		REQUIRE(dtStatusSucceed(query->findNearestPoly(center, halfExtents, &filter, &ref, nearestPt)));
		REQUIRE(ref == 0);
	}

	dtFreeNavMeshQuery(query);
	dtFreeNavMesh(navMesh);
}

TEST_CASE("dtNavMesh::addTile off-mesh connections")
{
	const bool buildBvTree = GENERATE(true, false);
	CAPTURE(buildBvTree);

	dtNavMesh* navMesh = allocTiledNavMesh();

	SECTION("An end above the neighbour tile's floor is not connected to it")
	{
		const float offMeshConVerts[] = {
			5.0f, 0.0f, 5.0f,
			15.0f, 30.0f, 5.0f,
		};
		int dataSize = 0;
		unsigned char* data = buildFloorTile(0, buildBvTree, offMeshConVerts, &dataSize);
		addTile(navMesh, data, dataSize);
		data = buildFloorTile(1, buildBvTree, 0, &dataSize);
		addTile(navMesh, data, dataSize);

		const dtNavMesh* nav = navMesh;
		const dtMeshTile* start = nav->getTileAt(0, 0, 0);
		const dtMeshTile* end = nav->getTileAt(1, 0, 0);
		REQUIRE(start);
		REQUIRE(end);
		REQUIRE(start->header->offMeshConCount == 1);

		const dtOffMeshConnection* con = &start->offMeshCons[0];
		const dtPoly* conPoly = &start->polys[con->poly];
		REQUIRE(start->verts[conPoly->verts[1] * 3 + 1] == Catch::Approx(30.0f));

		const dtPolyRef endBase = nav->getPolyRefBase(end);
		for (unsigned int i = conPoly->firstLink; i != DT_NULL_LINK; i = start->links[i].next)
		{
			unsigned int salt, it, ip;
			nav->decodePolyId(start->links[i].ref, salt, it, ip);
			REQUIRE(nav->encodePolyId(salt, it, 0) != endBase);
		}
	}

	dtFreeNavMesh(navMesh);
}
