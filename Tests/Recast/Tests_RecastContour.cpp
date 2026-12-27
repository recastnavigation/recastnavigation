#include "catch2/catch_amalgamated.hpp"

#include "Recast.h"

namespace
{
// Returns > 0 if c is on the left side of the line through a and b, < 0 if it is on the right side, 0 if it is on the line.
int side(const int* a, const int* b, const int* c)
{
	return (b[0] - a[0]) * (c[2] - a[2]) - (c[0] - a[0]) * (b[2] - a[2]);
}

bool segmentsCross(const int* a, const int* b, const int* c, const int* d)
{
	const int abc = side(a, b, c);
	const int abd = side(a, b, d);
	const int cda = side(c, d, a);
	const int cdb = side(c, d, b);
	return ((abc > 0 && abd < 0) || (abc < 0 && abd > 0)) && ((cda > 0 && cdb < 0) || (cda < 0 && cdb > 0));
}
}

TEST_CASE("rcBuildContours", "[recast, contour]")
{
	rcContext context(false);

	SECTION("Merging a hole into the outline does not create crossing edges")
	{
		// '.' is walkable, '#' is not.
		const int size = 12;
		const char* map[size] = {
			"............",
			"............",
			"............",
			"............",
			"............",
			"..#.........",
			".##.........",
			"....#.......",
			"....#.......",
			"....#.######",
			"....#.......",
			"....#.......",
		};

		const float bmin[3] = { 0, 0, 0 };
		const float bmax[3] = { size, 10, size };
		rcHeightfield* heightfield = rcAllocHeightfield();
		REQUIRE(heightfield != NULL);
		REQUIRE(rcCreateHeightfield(&context, *heightfield, size, size, bmin, bmax, 1, 1));
		for (int z = 0; z < size; ++z)
		{
			for (int x = 0; x < size; ++x)
			{
				if (map[z][x] == '.')
				{
					REQUIRE(rcAddSpan(&context, *heightfield, x, z, 0, 1, RC_WALKABLE_AREA, 1));
				}
			}
		}

		rcCompactHeightfield* compactHeightfield = rcAllocCompactHeightfield();
		REQUIRE(compactHeightfield != NULL);
		REQUIRE(rcBuildCompactHeightfield(&context, 2, 1, *heightfield, *compactHeightfield));

		// Put everything in a single region so that the unwalkable area that does not touch the border becomes a hole.
		for (int i = 0; i < compactHeightfield->spanCount; ++i)
		{
			compactHeightfield->spans[i].reg = 1;
		}
		compactHeightfield->maxRegions = 1;

		rcContourSet* contourSet = rcAllocContourSet();
		REQUIRE(contourSet != NULL);
		REQUIRE(rcBuildContours(&context, *compactHeightfield, 1.3f, 0, *contourSet, 0));

		int numCrossings = 0;
		int numContours = 0;
		for (int c = 0; c < contourSet->nconts; ++c)
		{
			const rcContour& contour = contourSet->conts[c];
			if (contour.nverts > 0)
			{
				++numContours;
			}
			for (int i = 0; i < contour.nverts; ++i)
			{
				const int* a = &contour.verts[i * 4];
				const int* b = &contour.verts[((i + 1) % contour.nverts) * 4];
				for (int j = i + 1; j < contour.nverts; ++j)
				{
					const int* p = &contour.verts[j * 4];
					const int* q = &contour.verts[((j + 1) % contour.nverts) * 4];
					if (segmentsCross(a, b, p, q))
					{
						++numCrossings;
					}
				}
			}
		}

		// The hole is merged into the outline so only 1 contour remains.
		CHECK(numContours == 1);
		CHECK(numCrossings == 0);

		rcFreeContourSet(contourSet);
		rcFreeCompactHeightfield(compactHeightfield);
		rcFreeHeightField(heightfield);
	}
}
