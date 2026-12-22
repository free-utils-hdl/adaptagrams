/*
 * vim: ts=4 sw=4 et tw=0 wm=0
 *
 * libavoid - Fast, Incremental, Object-avoiding Line Router
 *
 * Copyright (C) 2009-2014  Monash University
 *
 * This library is free software; you can redistribute it and/or
 * modify it under the terms of the GNU Lesser General Public
 * License as published by the Free Software Foundation; either
 * version 2.1 of the License, or (at your option) any later version.
 * See the file LICENSE.LGPL distributed with the library.
 *
 * Licensees holding a valid commercial license may use this file in
 * accordance with the commercial license agreement provided with the
 * library.
 *
 * This library is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 *
 * Author(s):  Michael Wybrow
*/


#include <cstdlib>
#include <cfloat>
#include <cmath>
#include <functional>
#include <set>
#include <map>
#include <list>
#include <iterator>
#include <algorithm>

#include "libavoid/router.h"
#include "libavoid/geomtypes.h"
#include "libavoid/shape.h"
#include "libavoid/orthogonal.h"
#include "libavoid/nudging.h"
#include "libavoid/connend.h"
#include "libavoid/connector.h"
#include "libavoid/junction.h"
#include "libavoid/vpsc.h"
#include "libavoid/assertions.h"
#include "libavoid/scanline.h"
#include "libavoid/debughandler.h"


namespace Avoid {


// Weights:
static const double freeWeight   = 0.00001;
static const double strongWeight = 0.001;
static const double strongerWeight = 1.0;
static const double fixedWeight  = 100000;

// When segments don't fit with the ideal nudging distance between them,
// nudging reduces the distance in this many equal steps.
static const double nudgeReductionSteps = 10.0;


// A pair of unsigned values that can be compared and used as the keys
// for sets and maps.
class UnsignedPair
{
    public:
        UnsignedPair(unsigned ind1, unsigned ind2)
        {
            COLA_ASSERT(ind1 != ind2);
            // Assign the lesser value to m_index1.  Keep the full
            // width of ConnRef::id(): storing it in an unsigned short
            // truncated ids modulo 65536, so an unrelated connector
            // could collide with a shared-path pair (Aksem #91).
            m_index1 = (ind1 < ind2) ? ind1 : ind2;
            // Assign the greater value to m_index2.
            m_index2 = (ind1 > ind2) ? ind1 : ind2;
        }

        bool operator<(const UnsignedPair& rhs) const
        {
            if (m_index1 != rhs.m_index1)
            {
                return m_index1 < rhs.m_index1;
            }
            return m_index2 < rhs.m_index2;
        }
    private:
        unsigned int m_index1;
        unsigned int m_index2;
};
typedef std::set<UnsignedPair> UnsignedPairSet;


// Used to sort points when merging NudgingShiftSegments.
// Sorts the indexes, by point position in one dimension.
class CmpIndexes
{
    public:
        CmpIndexes(ConnRef *conn, size_t dim)
            : connRef(conn),
              dimension(dim)
        {
        }
        bool operator()(size_t lhs, size_t rhs)
        {
            return connRef->displayRoute().ps[lhs][dimension] <
                    connRef->displayRoute().ps[rhs][dimension];
        }
    private:
        ConnRef *connRef;
        size_t dimension;
};


class NudgingShiftSegment : public ShiftSegment
{
    public:
        // For shiftable segments.
        NudgingShiftSegment(ConnRef *conn, const size_t low, const size_t high,
                bool isSBend, bool isZBend, const size_t dim, double minLim,
                double maxLim)
            : ShiftSegment(dim),
              connRef(conn),
              variable(nullptr),
              fixed(false),
              finalSegment(false),
              endsInShape(false),
              singleConnectedSegment(false),
              comparedMembers(0),
              sBend(isSBend),
              zBend(isZBend)
        {
            indexes.push_back(low);
            indexes.push_back(high);
            minSpaceLimit = minLim;
            maxSpaceLimit = maxLim;
        }
        // For fixed segments.
        NudgingShiftSegment(ConnRef *conn, const size_t low, const size_t high,
                const size_t dim)
            : ShiftSegment(dim),
              connRef(conn),
              variable(nullptr),
              fixed(true),
              finalSegment(false),
              endsInShape(false),
              singleConnectedSegment(false),
              comparedMembers(0),
              sBend(false),
              zBend(false)
        {
            indexes.push_back(low);
            indexes.push_back(high);
            // This has no space to shift.
            minSpaceLimit = lowPoint()[dim];
            maxSpaceLimit = lowPoint()[dim];
        }
        virtual ~NudgingShiftSegment()
        {
        }
        Point& lowPoint(void)
        {
            return connRef->displayRoute().ps[indexes.front()];
        }
        Point& highPoint(void)
        {
            return connRef->displayRoute().ps[indexes.back()];
        }
        const Point& lowPoint(void) const
        {
            return connRef->displayRoute().ps[indexes.front()];
        }
        const Point& highPoint(void) const
        {
            return connRef->displayRoute().ps[indexes.back()];
        }
        double nudgeDistance(void) const
        {
            return connRef->router()->routingParameter(idealNudgingDistance);
        }
        bool immovable(void) const
        {
            return ! zigzag();
        }
        void createSolverVariable(const bool justUnifying)
        {
            bool nudgeFinalSegments = connRef->router()->routingOption(
                    nudgeOrthogonalSegmentsConnectedToShapes);
            int varID = freeSegmentID;
            double varPos = lowPoint()[dimension];
            double weight = freeWeight;
            if (nudgeFinalSegments && finalSegment)
            {
                weight = strongWeight;

                if (singleConnectedSegment && !justUnifying)
                {
                    // This is a single segment connector bridging
                    // two shapes.  So, we want to try to keep it
                    // centred rather than shift it.
                    // Don't do this during Unifying stage, or else
                    // these connectors could end up at slightly
                    // different positions and get the wrong ordering
                    // for nudging.
                    weight = strongerWeight;
                }
            }
            else if (checkpoints.size() > 0)
            {
                weight = strongWeight;
            }
            else if (zigzag())
            {
                COLA_ASSERT(minSpaceLimit > -CHANNEL_MAX);
                COLA_ASSERT(maxSpaceLimit < CHANNEL_MAX);

                // For zigzag bends, take the middle as ideal.
                varPos = minSpaceLimit + ((maxSpaceLimit - minSpaceLimit) / 2);
            }
            else if (fixed)
            {
                // Fixed segments shouldn't get moved.
                weight = fixedWeight;
                varID = fixedSegmentID;
            }
            else if ( ! finalSegment )
            {
                // Set a higher weight for c-bends to stop them sometimes
                // getting pushed out into channels by more-free connectors
                // to the "inner" side of them.
                weight = strongWeight;
            }

            variable = new Variable(varID, varPos, weight);
        }

        void updatePositionsFromSolver(const bool justUnifying)
        {
            (void) justUnifying; // otherwise used only with DEBUGHANDLER
            if (fixed)
            {
                return;
            }
            double newPos = variable->finalPosition;

            // The solver can sometimes cause variables to be outside their
            // limits by a tiny amount, since all variables are held by
            // weights.  Thus, just make sure they stay in their limits.
            newPos = std::max(newPos, minSpaceLimit);
            newPos = std::min(newPos, maxSpaceLimit);

#ifdef NUDGE_DEBUG
            printf("Pos: %lX, %.16f\n", (long) connRef, newPos);
#endif
            for (size_t it = 0; it < indexes.size(); ++it)
            {
                size_t index = indexes[it];
                connRef->displayRoute().ps[index][dimension] = newPos;
            }

#ifdef DEBUGHANDLER
            if (!justUnifying && connRef->router()->debugHandler())
            {
                connRef->router()->debugHandler()->updateConnectorRoute(
                        connRef, static_cast<int>(indexes[0]),
                        static_cast<int>(indexes[indexes.size() - 1]));
            }
#endif
        }
        int fixedOrder(bool& isFixed) const
        {
            double nudgeDist = nudgeDistance();
            double pos = lowPoint()[dimension];
            bool minLimited = ((pos - minSpaceLimit) < nudgeDist);
            bool maxLimited = ((maxSpaceLimit - pos) < nudgeDist);

            if (fixed || (minLimited && maxLimited))
            {
                isFixed = true;
                return 0;
            }
            else if (minLimited)
            {
                return 1;
            }
            else if (maxLimited)
            {
                return -1;
            }
            return 0;
        }
        int order(void) const
        {
            if (lowC())
            {
                return -1;
            }
            else if (highC())
            {
                return 1;
            }
            return 0;
        }
        bool zigzag(void) const
        {
            return sBend || zBend;
        }
        // Returns the direction (-1 or 1) in which the route continues from
        // the given end of this segment, if the adjoining segment is a fixed
        // first or last segment of the connector.  Returns 0 otherwise, and if
        // that segment has no length or idealNudgingDistance is 0.
        // Otherwise, limit is set to the position up to which this segment
        // can move in that direction and keep the fixed segment.  If it moved
        // onto the fixed segment's far end, which is the connector's end
        // point, the connector would leave that point sideways, and if it
        // moved past it, the opposite way.  What is kept is short, the
        // smallest separation that nudging uses, since the longer it is, the
        // fewer collinear fixed segments can be kept apart.
        int fixedFinalNeighbourDirection(const bool atLowEnd,
                double& limit) const
        {
            // With a nudging distance of 0 nothing is separated, and there is
            // no length of the fixed segment to keep either.
            if ((indexes.size() != 2) || (nudgeDistance() == 0) ||
                    connRef->router()->routingOption(
                        nudgeOrthogonalSegmentsConnectedToShapes))
            {
                return 0;
            }
            const PolyLine& route = connRef->displayRoute();
            const size_t endIndex = atLowEnd ? indexes.front() : indexes.back();
            const size_t otherIndex = atLowEnd ? indexes.back() : indexes.front();
            size_t neighbourIndex;
            if ((endIndex + 1 == otherIndex) && (endIndex == 1))
            {
                neighbourIndex = 0;
            }
            else if ((otherIndex + 1 == endIndex) &&
                    (endIndex + 2 == route.size()))
            {
                neighbourIndex = endIndex + 1;
            }
            else
            {
                return 0;
            }
            const double position = route.ps[endIndex][dimension];
            const double delta = route.ps[neighbourIndex][dimension] - position;
            const int direction = (delta < 0) ? -1 : ((delta > 0) ? 1 : 0);
            limit = position + direction *
                    std::max(0.0, fabs(delta) - (nudgeDistance() /
                                             nudgeReductionSteps));
            return direction;
        }
        // Two segments of different connectors can each adjoin a fixed first
        // or last segment where both of these lie on the same line, e.g.,
        // for ports at the same height.  The fixed segments can't be nudged
        // apart, so they can overlap unless these segments are ordered so that
        // the fixed segments head away from each other:
        //
        //    X---+                 X-------+
        //        |                         |
        //    X---+---+---X   ==>   X---+   +---X
        //            |                 |
        //            +---X             +---X
        //
        // Returns -1 if this segment has to be placed before rhs, 1 if it
        // has to be placed after rhs, or 0 if there is no such requirement.
        //
        // There is none if the segments can't get into that order within the
        // limits that limitsKeepingFixedNeighbours() gives, with the smallest
        // separation that nudging uses between them.  There is none
        // either if their channels don't meet: the segments can't change
        // places then, and separating them would only move them for nothing.
        // Nor is there one if either connector has a fixed route, which must
        // stay as it was given.
        // If the two ends of the segments need opposite orders, the low end
        // decides.
        int orderForCollinearFixedNeighbours(
                const NudgingShiftSegment *rhs) const
        {
            if ((connRef == rhs->connRef) ||
                    (minSpaceLimit > rhs->maxSpaceLimit) ||
                    (rhs->minSpaceLimit > maxSpaceLimit))
            {
                return 0;
            }
            const size_t altDim = (dimension + 1) % 2;
            for (int end = 0; end < 2; ++end)
            {
                const bool atLowEnd = (end == 0);
                const Point& endPt = atLowEnd ? lowPoint() : highPoint();
                for (int rhsEnd = 0; rhsEnd < 2; ++rhsEnd)
                {
                    const bool rhsAtLowEnd = (rhsEnd == 0);
                    const Point& rhsEndPt = rhsAtLowEnd ?
                            rhs->lowPoint() : rhs->highPoint();
                    if (endPt[altDim] != rhsEndPt[altDim])
                    {
                        continue;
                    }
                    double limit = 0;
                    const int direction =
                            fixedFinalNeighbourDirection(atLowEnd, limit);
                    const int rhsDirection = rhs->fixedFinalNeighbourDirection(
                            rhsAtLowEnd, limit);
                    if ((direction == 0) || (rhsDirection != -direction))
                    {
                        continue;
                    }
                    // Checked here and not at the start of the function, because
                    // few pairs get this far, and the calls for every pair take
                    // measurable time.
                    if (connRef->hasFixedRoute() ||
                            rhs->connRef->hasFixedRoute())
                    {
                        return 0;
                    }
                    // The segment whose fixed segment heads towards lower
                    // positions has to be placed first, if there is room for
                    // it.
                    double minLimit, maxLimit, rhsMinLimit, rhsMaxLimit;
                    limitsKeepingFixedNeighbours(minLimit, maxLimit);
                    rhs->limitsKeepingFixedNeighbours(rhsMinLimit, rhsMaxLimit);
                    const double room = (direction < 0) ?
                            (rhsMaxLimit - minLimit) : (maxLimit - rhsMinLimit);
                    if (room >= (nudgeDistance() / nudgeReductionSteps))
                    {
                        return direction;
                    }
                }
            }
            return 0;
        }
        // Returns whether the solution in variable is within the limits that
        // limitsKeepingFixedNeighbours() gives.  Always true for a fixed
        // segment, which isn't moved to its solution.
        bool solvedWithinLimits(void) const
        {
            double minLimit, maxLimit;
            limitsKeepingFixedNeighbours(minLimit, maxLimit);
            return fixed || ((variable->finalPosition > minLimit - 0.0001) &&
                    (variable->finalPosition < maxLimit + 0.0001));
        }
        // Sets minLimit and maxLimit to the channel of this segment, narrowed
        // to the limits that the fixed segments it adjoins set (see
        // fixedFinalNeighbourDirection()).
        void limitsKeepingFixedNeighbours(double& minLimit,
                double& maxLimit) const
        {
            minLimit = minSpaceLimit;
            maxLimit = maxSpaceLimit;
            for (int end = 0; end < 2; ++end)
            {
                double limit = 0;
                const int direction =
                        fixedFinalNeighbourDirection(end == 0, limit);
                if (direction < 0)
                {
                    minLimit = std::max(minLimit, limit);
                }
                else if (direction > 0)
                {
                    maxLimit = std::min(maxLimit, limit);
                }
            }
        }
        // This counts segments that are collinear and share an endpoint as
        // overlapping.  This allows them to be nudged apart where possible.
        bool overlapsWith(const ShiftSegment *rhsSuper, const size_t dim) const
        {
            const NudgingShiftSegment *rhs =
                    static_cast<const NudgingShiftSegment *> (rhsSuper);
            size_t altDim = (dim + 1) % 2;
            const Point& lowPt = lowPoint();
            const Point& highPt = highPoint();
            const Point& rhsLowPt = rhs->lowPoint();
            const Point& rhsHighPt = rhs->highPoint();
            if ( (lowPt[altDim] < rhsHighPt[altDim]) &&
                    (rhsLowPt[altDim] < highPt[altDim]))
            {
                // The segments overlap.
                if ( (minSpaceLimit <= rhs->maxSpaceLimit) &&
                        (rhs->minSpaceLimit <= maxSpaceLimit) )
                {
                    return true;
                }
            }
            else if ( (lowPt[altDim] == rhsHighPt[altDim]) ||
                      (rhsLowPt[altDim] == highPt[altDim]) )
            {
                bool nudgeColinearSegments = connRef->router()->routingOption(
                        nudgeOrthogonalTouchingColinearSegments);

                if ( (minSpaceLimit <= rhs->maxSpaceLimit) &&
                        (rhs->minSpaceLimit <= maxSpaceLimit) )
                {
                    // The segments could touch at one end.
                    if (connRef->router()->routingParameter(
                            fixedSharedPathPenalty) > 0)
                    {
                        // If we are routing with a fixedSharedPathPenalty
                        // then we don't want these segments to ever touch
                        // or slide past each other, so they are always
                        // considered to be overlapping.
                        return true;
                    }
                    else if ((rhs->sBend && sBend) || (rhs->zBend && zBend))
                    {
                        // Count them as overlapping for nudging if they
                        // are both s-bends or both z-bends, i.e., when
                        // the ordering would matter.
                        return nudgeColinearSegments;
                    }
                    else if ((rhs->finalSegment && finalSegment) &&
                            (rhs->connRef == connRef))
                    {
                        return nudgeColinearSegments;
                    }
                }
            }
            return false;
        }
        // These segments are allowed to drift into alignment but don't have to.
        bool canAlignWith(const NudgingShiftSegment *rhs,
                const size_t dim) const
        {
            COLA_UNUSED(dim);

            if (connRef != rhs->connRef)
            {
                return false;
            }

            // Don't allow segments of the same connector to drift together
            // where one of them goes via a checkpoint.  We want the path
            // through the checkpoint to be maintained.
            bool hasCheckpoints = checkpoints.size() > 0;
            bool rhsHasCheckpoints = rhs->checkpoints.size() > 0;
            if (hasCheckpoints || rhsHasCheckpoints)
            {
                return false;
            }
            return true;
        }
        // These segments should align with each other.
        bool shouldAlignWith(const ShiftSegment *rhsSuper,
                const size_t dim) const
        {
            const NudgingShiftSegment *rhs =
                    static_cast<const NudgingShiftSegment *> (rhsSuper);
            if ((connRef == rhs->connRef) && finalSegment &&
                    rhs->finalSegment && overlapsWith(rhs, dim))
            {
                // If both the segments are in shapes then we know limits
                // and can align.  Otherwise we do this just for segments
                // that are very close together, since these will often
                // prevent nudging, or force it to have a tiny separation
                // value.
                if ((endsInShape && rhs->endsInShape) ||
                        (fabs(lowPoint()[dim] - rhs->lowPoint()[dim]) < 10))
                {
                    return true;
                }
            }
            else if ((connRef == rhs->connRef) &&
                     // Not both final
                     ((finalSegment & rhs->finalSegment) != true))
            {
                bool hasCheckpoints = checkpoints.size() > 0;
                bool rhsHasCheckpoints = rhs->checkpoints.size() > 0;

                if (hasCheckpoints != rhsHasCheckpoints)
                {
                    // At least one segment has checkpoints, but not both.

                    size_t altDim = (dim + 1) % 2;
                    double space = fabs(lowPoint()[dim] - rhs->lowPoint()[dim]);
                    double touchPos = 0.0;
                    bool couldTouch = false;
                    if (lowPoint()[altDim] == rhs->highPoint()[altDim])
                    {
                        couldTouch = true;
                        touchPos = lowPoint()[altDim];
                    }
                    else if (highPoint()[altDim] == rhs->lowPoint()[altDim])
                    {
                        couldTouch = true;
                        touchPos = highPoint()[altDim];
                    }

                    // We should align these so long as they are close
                    // together (<= 10) and there isn't a checkpoint at the
                    // touch point, i.e., we'd be altering the edges leading
                    // into the checkpoint.  We want to keep these in place
                    // and opportunistically move other edges to align with
                    // them.
                    return couldTouch && (space <= 10) &&
                            !hasCheckpointAtPosition(touchPos, altDim) &&
                            !rhs->hasCheckpointAtPosition(touchPos, altDim);
                }
            }
            return false;
        }
        // Used for merging segments with end segments that should appear as
        // a single segment.
        void mergeWith(const ShiftSegment *rhsSuper, const size_t dim)
        {
            // Adjust limits.
            minSpaceLimit = std::max(minSpaceLimit, rhsSuper->minSpaceLimit);
            maxSpaceLimit = std::min(maxSpaceLimit, rhsSuper->maxSpaceLimit);

            // Find a new position for the segment, taking into account
            // the two original positions and the combined limits.
            double segmentPos = lowPoint()[dimension];
            double segment2Pos = rhsSuper->lowPoint()[dimension];
            if (segment2Pos < segmentPos)
            {
                segmentPos -= ((segmentPos - segment2Pos) / 2.0);
            }
            else if (segment2Pos > segmentPos)
            {
                segmentPos += ((segment2Pos - segmentPos) / 2.0);
            }
            segmentPos = std::max(minSpaceLimit, segmentPos);
            segmentPos = std::min(maxSpaceLimit, segmentPos);

            // Merge the index lists and sort the new list.
            const NudgingShiftSegment *rhs =
                    static_cast<const NudgingShiftSegment *> (rhsSuper);
            indexes.insert(indexes.end(), rhs->indexes.begin(), rhs->indexes.end());
            size_t altDim = (dim + 1) % 2;
            CmpIndexes compare(connRef, altDim);
            sort(indexes.begin(), indexes.end(), compare);

            // Apply the new positon to all points to keep them constant.
            for (size_t it = 0; it < indexes.size(); ++it)
            {
                size_t index = indexes[it];
                connRef->displayRoute().ps[index][dimension] = segmentPos;
            }
        }
        bool hasCheckpointAtPosition(const double position,
                const size_t dim) const
        {
            for (size_t cp = 0; cp < checkpoints.size(); ++cp)
            {
                if (checkpoints[cp][dim] == position)
                {
                    return true;
                }
            }
            return false;
        }

        ConnRef *connRef;
        Variable *variable;
        std::vector<size_t> indexes;
        bool fixed;
        bool finalSegment;
        bool endsInShape;
        bool singleConnectedSegment;
        std::vector<Point> checkpoints;
        // In takeRegion(), once a second segment joins the region: this
        // segment doesn't have to be compared again with the members before
        // this index, in the order they joined.  Has no meaning otherwise.
        size_t comparedMembers;
    private:
        bool sBend;
        bool zBend;
        bool lowC(void) const
        {
            // This is true if this is a cBend and its adjoining points
            // are at lower positions.
            if (!finalSegment && !zigzag() && !fixed &&
                    (minSpaceLimit == lowPoint()[dimension]))
            {
                return true;
            }
            return false;
        }
        bool highC(void) const
        {
            // This is true if this is a cBend and its adjoining points
            // are at higher positions.
            if (!finalSegment && !zigzag() && !fixed &&
                    (maxSpaceLimit == lowPoint()[dimension]))
            {
                return true;
            }
            return false;
        }
};



enum ScanVisDirFlag {
    VisDirNone  = 0,
    VisDirUp    = 1,
    VisDirDown  = 2
};
typedef unsigned int ScanVisDirFlags;


// Returns a bitfield of the directions of visibility in terms of the scanline
// in a particular dimension dimension.  It will return either ConnDirDown
// (meaning visibility to lower position values) or ConnDirUp (for visibility
// towards higher position values).
//
static ScanVisDirFlags getPosVertInfDirections(VertInf *v, size_t dim)
{
    if (dim == XDIM) // X-dimension
    {
        unsigned int dirs = v->visDirections & (ConnDirLeft | ConnDirRight);
        if (dirs == (ConnDirLeft | ConnDirRight))
        {
            return (VisDirDown | VisDirUp);
        }
        else if (dirs == ConnDirLeft)
        {
            return VisDirDown;
        }
        else if (dirs == ConnDirRight)
        {
            return VisDirUp;
        }
    }
    else if (dim == YDIM) // Y-dimension
    {
        unsigned int dirs = v->visDirections & (ConnDirDown | ConnDirUp);
        if (dirs == (ConnDirDown | ConnDirUp))
        {
            return (VisDirDown | VisDirUp);
        }
        else if (dirs == ConnDirDown)
        {
            // libavoid's Y-axis points downwards, so where the user has
            // specified visibility downwards, this results in visibility to
            // higher scanline positition values.
            return VisDirUp;
        }
        else if (dirs == ConnDirUp)
        {
            // libavoid's Y-axis points downwards, so where the user has
            // specified visibility upwards, this results in visibility to
            // lower scanline positition values.
            return VisDirDown;
        }
    }

    // Can occur for ConnDirNone visibility.
    return VisDirNone;
}


struct PosVertInf
{
    PosVertInf(double p, VertInf *vI, ScanVisDirFlags d = VisDirNone)
        : pos(p),
          vert(vI),
          dirs(d)
    {
    }

    bool operator<(const PosVertInf& rhs) const
    {
        if (pos != rhs.pos)
        {
            return pos < rhs.pos;
        }
        if ((vert->id == rhs.vert->id) && (vert->id == dummyOrthogID))
        {
            // Multiple dummy nodes can get placed at the same point for
            // multiple ShapeConnectionPins on junctions (outside of shapes).
            // We only need one at each position, so multiples can be seen
            // as equal here.
            return false;
        }
        if (vert->id != rhs.vert->id)
        {
            return vert->id < rhs.vert->id;
        }
        if (dirs != rhs.dirs)
        {
            return dirs < rhs.dirs;
        }
        // Two connection pins on one shape at the same position share the
        // same VertID and can have the same visibility directions.  Tie-break
        // by the vertex's unique id so the sweep keeps both instead of
        // treating them as equal and dropping the second (Aksem #107).  The
        // dummy case above deliberately stays equal.
        if (vert->uniqueId != rhs.vert->uniqueId)
        {
            return vert->uniqueId < rhs.vert->uniqueId;
        }
        return std::less<const VertInf *>()(vert, rhs.vert);
    }

    double pos;
    VertInf *vert;

    // A bitfield marking the direction of visibility (in this dimension)
    // made up of VisDirDown (for visibility towards lower position values)
    // and VisDirUp (for visibility towards higher position values).
    //
    ScanVisDirFlags dirs;
};


struct CmpVertInf
{
    bool operator()(const VertInf* u, const VertInf* v) const
    {
        // Comparator for VertSet, an ordered set of VertInf pointers.
        // It is assumed vertical sets of points will all have the same
        // x position and horizontal sets all share a y position, so this
        // method can be used to sort both these sets.
        COLA_ASSERT((u->point.x == v->point.x) || (u->point.y == v->point.y));
        if (u->point.x != v->point.x)
        {
            return u->point.x < v->point.x;
        }
        else if (u->point.y != v->point.y)
        {
            return u->point.y < v->point.y;
        }
        // Break ties by creation order, not address order, so results do
        // not depend on heap layout.
        if (u->uniqueId != v->uniqueId)
        {
            return u->uniqueId < v->uniqueId;
        }
        // Only possible after all 2^64 ids have been used; never merge two
        // distinct vertices.
        return std::less<const VertInf *>()(u, v);
    }
};


typedef std::set<VertInf *, CmpVertInf> VertSet;

// A set of points to break the line segment,
// along with vertices for these points.
typedef std::set<PosVertInf> BreakpointSet;

// Temporary structure used to store the possible horizontal visibility
// lines arising from the vertical sweep.
class LineSegment
{
public:
    LineSegment(const double& b, const double& f, const double& p,
            bool ss = false, VertInf *bvi = nullptr, VertInf *fvi = nullptr)
        : begin(b),
          finish(f),
          pos(p),
          shapeSide(ss),
          order(0)
    {
        COLA_ASSERT(begin < finish);

        if (bvi)
        {
            insertVert(bvi);
        }
        if (fvi)
        {
            insertVert(fvi);
        }
    }
    LineSegment(const double& bf, const double& p, VertInf *bfvi = nullptr)
        : begin(bf),
          finish(bf),
          pos(p),
          shapeSide(false),
          order(0)
    {
        if (bfvi)
        {
            insertVert(bfvi);
        }
    }

    // Order by begin, pos, finish.
    bool operator<(const LineSegment& rhs) const
    {
        if (begin != rhs.begin)
        {
            return begin < rhs.begin;
        }
        if (pos != rhs.pos)
        {
            return pos < rhs.pos;
        }
        if (finish != rhs.finish)
        {
            return finish < rhs.finish;
        }
        COLA_ASSERT(shapeSide == rhs.shapeSide);
        return false;
    }

    bool overlaps(const LineSegment& rhs) const
    {
        if ((begin == rhs.begin) && (pos == rhs.pos) &&
                (finish == rhs.finish))
        {
            // Lines are exactly equal.
            return true;
        }

        if (pos == rhs.pos)
        {
            if (((begin >= rhs.begin) && (begin <= rhs.finish)) ||
                ((rhs.begin >= begin) && (rhs.begin <= finish)) )
            {
                // They are colinear and overlap by some amount.
                return true;
            }
        }
        return false;
    }

    void insertVert(VertInf *vert)
    {
        std::pair<VertSet::iterator, bool> inserted = vertInfs.insert(vert);
        if (!inserted.second)
        {
            return;
        }
        std::map<double, VertInf *>::iterator it = vertsByX.find(vert->point.x);
        if (it == vertsByX.end())
        {
            vertsByX[vert->point.x] = vert;
        }
        else if (CmpVertInf()(vert, it->second))
        {
            it->second = vert;
        }
    }

    VertInf *firstVertAtX(double x) const
    {
        std::map<double, VertInf *>::const_iterator it = vertsByX.find(x);
        return (it != vertsByX.end()) ? it->second : nullptr;
    }

    void erasePrefixTo(VertSet::iterator endIt)
    {
        for (VertSet::iterator it = vertInfs.begin(); it != endIt; ++it)
        {
            std::map<double, VertInf *>::iterator found =
                    vertsByX.find((*it)->point.x);
            if ((found != vertsByX.end()) && (found->second == *it))
            {
                vertsByX.erase(found);
            }
        }
        vertInfs.erase(vertInfs.begin(), endIt);
    }

    void mergeVertInfs(const LineSegment& segment)
    {
        begin = std::min(begin, segment.begin);
        finish = std::max(finish, segment.finish);
        for (VertSet::const_iterator v = segment.vertInfs.begin();
                v != segment.vertInfs.end(); ++v)
        {
            insertVert(*v);
        }
    }

    VertInf *beginVertInf(void) const
    {
        if (vertInfs.empty())
        {
            return nullptr;
        }
        VertInf *inf = *vertInfs.begin();
        if ( ((inf->point.y == begin) && (inf->point.x == pos)) ||
             ((inf->point.x == begin) && (inf->point.y == pos)) )
        {
            // Only return the point if it is actually at the begin pos.
            return inf;
        }
        return nullptr;
    }
    VertInf *finishVertInf(void) const
    {
        if (vertInfs.empty())
        {
            return nullptr;
        }
        VertInf *inf = *vertInfs.rbegin();
        if ( ((inf->point.y == finish) && (inf->point.x == pos)) ||
             ((inf->point.x == finish) && (inf->point.y == pos)) )
        {
            // Only return the point if it is actually at the finish pos.
            return inf;
        }
        return nullptr;
    }

    VertInf *commitPositionX(Router *router, double posX)
    {
        std::map<double, VertInf *>::const_iterator existing =
                vertsByX.find(posX);
        if (existing != vertsByX.end())
        {
            return existing->second;
        }
        // A line that runs along a shape side creates its intersection
        // vertices as shape vertices, so that the visibility graph can
        // tell them apart from the free ones (see visibility.cpp): the
        // IDs decide which lines are broken at this point, and so the
        // routes (see visibilityGraphMerges.cpp).
        VertID vertId = dummyOrthogID;
        if (shapeSide)
        {
            vertId = dummyOrthogShapeID;
        }
        VertInf *found = new VertInf(router, vertId, Point(posX, pos));
        insertVert(found);
        return found;
    }
    // Set begin endpoint vertex if none has been assigned.
    void horiCommitBegin(Router *router, VertInf *vert = nullptr)
    {
        if (vert)
        {
            insertVert(vert);
        }

        if (vertInfs.empty() ||
                ((*vertInfs.begin())->point.x != begin))
        {
            if (begin != -DBL_MAX)
            {
                insertVert(new
                        VertInf(router, dummyOrthogID, Point(begin, pos)));
            }
        }
    }

    // Set begin endpoint vertex if none has been assigned.
    void horiCommitFinish(Router *router, VertInf *vert = nullptr)
    {
        if (vert)
        {
            insertVert(vert);
        }

        if (vertInfs.empty() ||
                ((*vertInfs.rbegin())->point.x != finish))
        {
            if (finish != DBL_MAX)
            {
                insertVert(new
                        VertInf(router, dummyOrthogID, Point(finish, pos)));
            }
        }
    }

    // Converts a section of the points list to a set of breakPoints.
    // Returns the first of the intersection points occurring at finishPos.
    VertSet::iterator addSegmentsUpTo(double finishPos)
    {
        VertSet::iterator firstIntersectionPt = vertInfs.end();
        for (VertSet::iterator vert = vertInfs.begin();
                vert != vertInfs.end(); ++vert)
        {
            if ((*vert)->point.x > finishPos)
            {
                // We're done.
                break;
            }

            breakPoints.insert(PosVertInf((*vert)->point.x, (*vert),
                        getPosVertInfDirections(*vert, XDIM)));

            if ((firstIntersectionPt == vertInfs.end()) &&
                    ((*vert)->point.x == finishPos))
            {
                firstIntersectionPt = vert;
            }
        }
        // Returns the first of the intersection points at finishPos.
        return firstIntersectionPt;
    }

    // Add visibility edge(s) for this segment.  There may be multiple if
    // one of the endpoints is shared by multiple connector endpoints.
    void addEdgeHorizontal(Router *router)
    {
        horiCommitBegin(router);
        horiCommitFinish(router);

        addSegmentsUpTo(finish);
    }

    // Set flags to show what can be passed on this visibility line.
    // This can be used later to disregard some edges in the visibility
    // graph when routing particular connectors.
    void setLongRangeVisibilityFlags(size_t dim)
    {
        // First, travel in one direction
        bool seenConnPt = false;
        bool seenShapeEdge = false;
        for (BreakpointSet::iterator nvert = breakPoints.begin();
                nvert != breakPoints.end(); ++nvert)
        {
            VertIDProps mask = 0;
            if (dim == XDIM)
            {
                if (seenConnPt)
                {
                    mask |= XL_CONN;
                }
                if (seenShapeEdge)
                {
                    mask |= XL_EDGE;
                }
            }
            else // if (dim == YDIM)
            {
                if (seenConnPt)
                {
                    mask |= YL_CONN;
                }
                if (seenShapeEdge)
                {
                    mask |= YL_EDGE;
                }
            }
            nvert->vert->orthogVisPropFlags |= mask;

            if (nvert->vert->id.isConnPt())
            {
                seenConnPt = true;
            }
            if (nvert->vert->id.isOrthShapeEdge())
            {
                seenShapeEdge = true;
            }
        }
        // Then in the other direction
        seenConnPt = false;
        seenShapeEdge = false;
        for (BreakpointSet::reverse_iterator rvert = breakPoints.rbegin();
                rvert != breakPoints.rend(); ++rvert)
        {
            VertIDProps mask = 0;
            if (dim == XDIM)
            {
                if (seenConnPt)
                {
                    mask |= XH_CONN;
                }
                if (seenShapeEdge)
                {
                    mask |= XH_EDGE;
                }
            }
            else // if (dim == YDIM)
            {
                if (seenConnPt)
                {
                    mask |= YH_CONN;
                }
                if (seenShapeEdge)
                {
                    mask |= YH_EDGE;
                }
            }
            rvert->vert->orthogVisPropFlags |= mask;

            if (rvert->vert->id.isConnPt())
            {
                seenConnPt = true;
            }
            if (rvert->vert->id.isOrthShapeEdge())
            {
                seenShapeEdge = true;
            }
        }
    }

    // Add visibility edge(s) for this segment up until an intersection.
    // Then, move the segment beginning to the intersection point, so we
    // later only consider the remainder of the segment.
    // There may be multiple segments added to the graph if the beginning
    // endpoint of the segment is shared by multiple connector endpoints.
    VertSet addEdgeHorizontalTillIntersection(Router *router,
            LineSegment& vertLine)
    {
        VertSet intersectionSet;

        horiCommitBegin(router);

        // Does a vertex already exist for this point.
        commitPositionX(router, vertLine.pos);

        // Generate segments and set end iterator to the first point
        // at the intersection position.
        VertSet::iterator restBegin = addSegmentsUpTo(vertLine.pos);

        // Add the intersections points to intersectionSet.
        VertSet::iterator restEnd = restBegin;
        while ((restEnd != vertInfs.end()) &&
                (*restEnd)->point.x == vertLine.pos)
        {
            ++restEnd;
        }
        intersectionSet.insert(restBegin, restEnd);

        // Adjust segment to remove processed portion.
        begin = vertLine.pos;
        erasePrefixTo(restBegin);

        return intersectionSet;
    }

    // Insert vertical breakpoints.
    void insertBreakpointsBegin(Router *router, LineSegment& vertLine)
    {
        VertInf *vert = nullptr;
        if (pos == vertLine.begin && vertLine.beginVertInf())
        {
            vert = vertLine.beginVertInf();
        }
        else if (pos == vertLine.finish && vertLine.finishVertInf())
        {
            vert = vertLine.finishVertInf();
        }
        horiCommitBegin(router, vert);

        VertInf *first = firstVertAtX(begin);
        if (first)
        {
            for (VertSet::iterator v = vertInfs.find(first);
                    (v != vertInfs.end()) && ((*v)->point.x == begin); ++v)
            {
                vertLine.breakPoints.insert(PosVertInf(pos, *v,
                        getPosVertInfDirections(*v, YDIM)));
            }
        }
    }

    // Insert vertical breakpoints.
    void insertBreakpointsFinish(Router *router, LineSegment& vertLine)
    {
        VertInf *vert = nullptr;
        if (pos == vertLine.begin && vertLine.beginVertInf())
        {
            vert = vertLine.beginVertInf();
        }
        else if (pos == vertLine.finish && vertLine.finishVertInf())
        {
            vert = vertLine.finishVertInf();
        }
        horiCommitFinish(router, vert);

        VertInf *first = firstVertAtX(finish);
        if (first)
        {
            for (VertSet::iterator v = vertInfs.find(first);
                    (v != vertInfs.end()) && ((*v)->point.x == finish); ++v)
            {
                vertLine.breakPoints.insert(PosVertInf(pos, *v,
                        getPosVertInfDirections(*v, YDIM)));
            }
        }
    }
    void generateVisibilityEdgesFromBreakpointSet(Router *router, size_t dim)
    {
        if (breakPoints.empty() || ((breakPoints.begin())->pos > begin))
        {
            // Add a begin point if there was not already an intersection
            // found at that point. Though, don't do this if the line
            // segment goes off to infinity -- we can't reach anything
            // by going in that direction!
            if (begin == -DBL_MAX)
            {
                // Shorten line to first intersection point.
                COLA_ASSERT(!breakPoints.empty());
                begin = breakPoints.begin()->pos;
            }
            else
            {
                // Add begin point.
                Point point(pos, pos);
                point[dim] = begin;
                VertInf *vert = new VertInf(router, dummyOrthogID, point);
                breakPoints.insert(PosVertInf(begin, vert));
            }
        }
        if (breakPoints.empty() || ((breakPoints.rbegin())->pos < finish))
        {
            // Add a finish point if there was not already an intersection
            // found at that point. Though, don't do this if the line
            // segment goes off to infinity -- we can't reach anything
            // by going in that direction!
            if (finish == DBL_MAX)
            {
                // Shorten line to last intersection point.
                finish = breakPoints.rbegin()->pos;
            }
            else
            {
                // Add finish point.
                Point point(pos, pos);
                point[dim] = finish;
                VertInf *vert = new VertInf(router, dummyOrthogID, point);
                breakPoints.insert(PosVertInf(finish, vert));
            }
        }

        // Set flags for orthogonal routing optimisation.
        setLongRangeVisibilityFlags(dim);

        const bool orthogonal = true;
        BreakpointSet::iterator vert, last;
#if 0
        last = breakPoints.end();
        for (vert = breakPoints.begin(); vert != breakPoints.end();)
        {
            if (vert->vert->id == dummyOrthogID)
            {
                if (last == breakPoints.end() ||
                        (last->vert->point != vert->vert->point))
                {
                    last = vert;
                }
                else
                {
                    // Already seen a dummy orthogonal point at this
                    // position, delete it.

            }
            else
            {
                ++vert;
            }
        }
#endif
        for (vert = last = breakPoints.begin(); vert != breakPoints.end();)
        {
            BreakpointSet::iterator firstPrev = last;
            while (last->vert->point[dim] != vert->vert->point[dim])
            {
                COLA_ASSERT(vert != last);
                // Assert points are not at the same position.
                COLA_ASSERT(vert->vert->point != last->vert->point);

                if (vert->vert->id.isConnPt() && last->vert->id.isConnPt())
                {
                    // Here we have a pair of two endpoints that are both
                    // connector endpoints and both are inside a shape.

                    // Give vert visibility back to the first non-connector
                    // endpoint vertex (i.e., the side of the shape).
                    BreakpointSet::iterator side = last;
                    while (side->vert->id.isConnPt())
                    {
                        if (side == breakPoints.begin())
                        {
                            break;
                        }
                        --side;
                    }
                    bool canSeeDown = (vert->dirs & VisDirDown);
                    if (canSeeDown && !(side->vert->id.isConnPt()))
                    {
                        EdgeInf *edge = new
                                EdgeInf(side->vert, vert->vert, orthogonal);
                        edge->setDist(vert->vert->point[dim] -
                                side->vert->point[dim]);
                    }

                    // Give last visibility back to the first non-connector
                    // endpoint vertex (i.e., the side of the shape).
                    side = vert;
                    while ((side != breakPoints.end()) &&
                            side->vert->id.isConnPt())
                    {
                        ++side;
                    }
                    bool canSeeUp = (last->dirs & VisDirUp);
                    if (canSeeUp && (side != breakPoints.end()))
                    {
                        EdgeInf *edge = new
                                EdgeInf(last->vert, side->vert, orthogonal);
                        edge->setDist(side->vert->point[dim] -
                                last->vert->point[dim]);
                    }
                }

                // The normal case.
                //
                // Note: It's okay to give two connector endpoints visibility
                // here since we only consider the partner endpoint as a
                // candidate while searching if it is the other endpoint of
                // the connector in question.
                //
                bool generateEdge = true;
                if (last->vert->id.isConnPt() && !(last->dirs & VisDirUp))
                {
                    // Don't generate the visibility segment if the ConnEnd
                    // doesn't have visibility in that direction.
                    generateEdge = false;
                }
                else if (vert->vert->id.isConnPt() && !(vert->dirs & VisDirDown))
                {
                    // Don't generate the visibility segment if the ConnEnd
                    // doesn't have visibility in that direction.
                    generateEdge = false;
                }
                if (generateEdge)
                {
                    EdgeInf *edge =
                            new EdgeInf(last->vert, vert->vert, orthogonal);
                    edge->setDist(vert->vert->point[dim] -
                            last->vert->point[dim]);
                }

                ++last;
            }

            ++vert;

            if ((vert != breakPoints.end()) &&
                    (last->vert->point[dim] == vert->vert->point[dim]))
            {
                // Still looking at same pair, just reset prev number pointer.
                last = firstPrev;
            }
            else
            {
                // vert has moved to the beginning of a group at a new
                // position.  Last is now in the right place, so do nothing.
            }
        }
    }

    double begin;
    double finish;
    double pos;

    // XXX shapeSide is unused and could possibly be removed?
    bool shapeSide;

    VertSet vertInfs;
    BreakpointSet breakPoints;
    LineSegment(LineSegment const &) = default;
    // Insertion order while the segments are built; reset to list order by
    // sort().  Used by HorizontalSegmentIndex and SegmentListWrapper.
    size_t order;
private:
    // First vertex at each x coordinate, so finding a vertex at a position
    // and adding breakpoints at an endpoint need not scan the whole set
    // (Aksem #89).  Pointers remain valid when a LineSegment is copied.
    std::map<double, VertInf *> vertsByX;
    // MSVC wants to generate the assignment operator and the default
    // constructor, but fails.  Therefore we declare them private and
    // don't implement them.
    LineSegment & operator=(LineSegment const &);
    LineSegment();
};

typedef std::list<LineSegment> SegmentList;

class SegmentListWrapper
{
    public:
        SegmentListWrapper() : _nextOrder(0), _sorted(false) {}

        LineSegment *insert(LineSegment segment)
        {
            // Only segments on the same line (same pos) can overlap, and
            // both sweeps insert the segments of a line together, in one
            // batch of events at that position, with batches in increasing
            // position (compare_events() sorts by pos first).
            //
            // Segments on one line are disjoint.  They are indexed by their
            // begin so an insert only visits the segments it overlaps instead
            // of every segment on the line (Aksem #89).  The surviving segment
            // is still the last overlapping segment in insertion order, and
            // it still spans the same union with the same vertex set, so the
            // graph and its creation order stay identical
            // (visibilityGraphMerges.cpp).
            COLA_ASSERT(_list.empty() || (_list.back().pos <= segment.pos));
            COLA_ASSERT(!_sorted);

            LineSegments* lineSegments = nullptr;
            SegmentLines::iterator lineIt = _lines.find(segment.pos);
            if (lineIt != _lines.end())
            {
                lineSegments = &lineIt->second;
            }

            if (lineSegments)
            {
                std::vector<LineSegments::iterator> overlapping;
                LineSegments::iterator after =
                        lineSegments->upper_bound(segment.finish);
                while (after != lineSegments->begin())
                {
                    LineSegments::iterator candidate = std::prev(after);
                    if (candidate->second->finish < segment.begin)
                    {
                        break;
                    }
                    overlapping.push_back(candidate);
                    after = candidate;
                }

                if (!overlapping.empty())
                {
                    std::vector<SegmentList::iterator> overlapIters;
                    overlapIters.reserve(overlapping.size());
                    for (size_t i = 0; i < overlapping.size(); ++i)
                    {
                        overlapIters.push_back(overlapping[i]->second);
                    }

                    // The last overlapping segment in insertion order
                    // survives.
                    LineSegments::iterator survivorEntry = overlapping[0];
                    for (size_t i = 1; i < overlapping.size(); ++i)
                    {
                        if (overlapping[i]->second->order >
                                survivorEntry->second->order)
                        {
                            survivorEntry = overlapping[i];
                        }
                    }
                    SegmentList::iterator survivor = survivorEntry->second;
                    for (size_t i = 0; i < overlapIters.size(); ++i)
                    {
                        if (overlapIters[i] != survivor)
                        {
                            survivor->mergeVertInfs(*overlapIters[i]);
                        }
                    }
                    survivor->mergeVertInfs(segment);

                    while (!overlapping.empty())
                    {
                        lineSegments->erase(overlapping.back());
                        overlapping.pop_back();
                    }
                    for (size_t i = 0; i < overlapIters.size(); ++i)
                    {
                        if (overlapIters[i] != survivor)
                        {
                            _list.erase(overlapIters[i]);
                        }
                    }
                    (*lineSegments)[survivor->begin] = survivor;
                    return &(*survivor);
                }
            }

            // Add this line.
            _list.push_back(segment);
            SegmentList::iterator newIt = std::prev(_list.end());
            newIt->order = _nextOrder++;
            if (!lineSegments)
            {
                _lines[segment.pos][newIt->begin] = newIt;
            }
            else
            {
                (*lineSegments)[newIt->begin] = newIt;
            }
            return &(*newIt);
        }

        // Sorts the merged segments and assigns each its final list order.
        // No inserts happen after sorting: intersecting segments with the
        // orthogonal lines erases or updates them in place.
        void sort(void)
        {
            _list.sort();
            _lines.clear();
            size_t order = 0;
            for (SegmentList::iterator it = _list.begin();
                    it != _list.end(); ++it)
            {
                it->order = order++;
            }
            _nextOrder = order;
            _sorted = true;
        }

        void clear(void)
        {
            _list.clear();
            _lines.clear();
            _nextOrder = 0;
            _sorted = false;
        }

        SegmentList& list(void)
        {
            return _list;
        }
    private:
        typedef std::map<double, SegmentList::iterator> LineSegments;
        typedef std::map<double, LineSegments> SegmentLines;

        SegmentList _list;
        SegmentLines _lines;
        size_t _nextOrder;
        bool _sorted;
};


// Index of the horizontal segments while the horizontal sweep intersects
// them with vertical visibility segments.  The old implementation scanned the
// whole list for every vertical segment, so a line with many disjoint segments
// made graph construction quadratic (Aksem #89).  Segments are grouped by
// their line (pos), and each line is indexed by its x start.  Operations for
// each vertical segment are still executed in the horizontal segments' list
// order, preserving vertex/edge creation order.
class HorizontalSegmentIndex
{
    public:
        explicit HorizontalSegmentIndex(SegmentList& segments)
            : _segments(segments)
        {
            size_t order = 0;
            for (SegmentList::iterator it = _segments.begin();
                    it != _segments.end(); ++it)
            {
                it->order = order;
                _orderIters.push_back(it);
                _linesByPos[it->pos][it->begin] = it;
                _finishes.insert(std::make_pair(it->finish, order));
                ++order;
            }
        }

        void intersect(Router *router, LineSegment& vertLine)
        {
            // XXX: It seems that this case can sometimes occur... maybe when
            // there are many overlapping rectangles.
            //COLA_ASSERT(vertLine.beginVertInf() == nullptr);
            //COLA_ASSERT(vertLine.finishVertInf() == nullptr);

            COLA_ASSERT(!_segments.empty());
            const double x = vertLine.pos;
            std::vector<Candidate> ops;

            // Segments whose finish lies before x are finalized now, in
            // list order, whichever vertical segment is processed first at x.
            std::set<std::pair<double, size_t> >::iterator finishIt =
                    _finishes.begin();
            while ((finishIt != _finishes.end()) && (finishIt->first < x))
            {
                const size_t order = finishIt->second;
                SegmentList::iterator it = _orderIters[order];
                finishIt = _finishes.erase(finishIt);
                removeLineEntry(it, it->begin);
                Candidate candidate;
                candidate.order = order;
                candidate.it = it;
                candidate.finished = true;
                ops.push_back(candidate);
            }

            // Active horizontal segments on the lines crossed by vertLine.
            // A line holds disjoint segments, so at most one contains x.
            for (SegmentLines::iterator lineIt =
                    _linesByPos.lower_bound(vertLine.begin);
                    (lineIt != _linesByPos.end()) &&
                    (lineIt->first <= vertLine.finish); ++lineIt)
            {
                LineSegments& lineSegments = lineIt->second;
                LineSegments::iterator xIt = lineSegments.upper_bound(x);
                if (xIt == lineSegments.begin())
                {
                    continue;
                }
                --xIt;
                SegmentList::iterator it = xIt->second;
                if (it->finish >= x)
                {
                    Candidate candidate;
                    candidate.order = it->order;
                    candidate.it = it;
                    candidate.finished = false;
                    ops.push_back(candidate);
                }
            }

            std::sort(ops.begin(), ops.end(), CandidateOrder());

            for (size_t i = 0; i < ops.size(); ++i)
            {
                SegmentList::iterator it = ops[i].it;
                LineSegment& horiLine = *it;

                if (ops[i].finished)
                {
                    // Add horizontal visibility segment and delete it.
                    horiLine.addEdgeHorizontal(router);
                    horiLine.generateVisibilityEdgesFromBreakpointSet(router,
                            XDIM);
                    _segments.erase(it);
                    continue;
                }

                const bool inVertSegRegion =
                        ((vertLine.begin <= horiLine.pos) &&
                         (vertLine.finish >= horiLine.pos));

                if (x == horiLine.begin)
                {
                    if (inVertSegRegion)
                    {
                        horiLine.insertBreakpointsBegin(router, vertLine);
                    }
                }
                else if (x == horiLine.finish)
                {
                    if (inVertSegRegion)
                    {
                        const double oldBegin = horiLine.begin;
                        const double oldFinish = horiLine.finish;
                        // Add horizontal visibility segment.
                        horiLine.addEdgeHorizontal(router);

                        horiLine.insertBreakpointsFinish(router, vertLine);

                        horiLine.generateVisibilityEdgesFromBreakpointSet(
                                router, XDIM);

                        // And we've now finished with the segment, so delete.
                        eraseSegment(it, oldBegin, oldFinish);
                    }
                }
                else if (x > horiLine.finish)
                {
                    const double oldBegin = horiLine.begin;
                    const double oldFinish = horiLine.finish;
                    // Add horizontal visibility segment.
                    horiLine.addEdgeHorizontal(router);
                    horiLine.generateVisibilityEdgesFromBreakpointSet(router,
                            XDIM);

                    // We've now swept past this horizontal segment, delete.
                    eraseSegment(it, oldBegin, oldFinish);
                }
                else
                {
                    COLA_ASSERT(x > horiLine.begin);
                    COLA_ASSERT(x < horiLine.finish);

                    if (inVertSegRegion)
                    {
                        const double oldBegin = horiLine.begin;
                        // Add horizontal visibility segment.
                        VertSet intersectionVerts =
                                horiLine.addEdgeHorizontalTillIntersection(
                                    router, vertLine);
                        updateLineEntry(it, oldBegin);

                        for (VertSet::iterator v =
                                intersectionVerts.begin();
                                v != intersectionVerts.end(); ++v)
                        {
                            vertLine.breakPoints.insert(PosVertInf(
                                    horiLine.pos, *v,
                                    getPosVertInfDirections(*v, YDIM)));
                        }
                    }
                }
            }

            // Split breakPoints set into visibility segments.
            vertLine.generateVisibilityEdgesFromBreakpointSet(router, YDIM);
        }

        void finalizeRemaining(Router *router)
        {
            for (SegmentList::iterator it = _segments.begin();
                    it != _segments.end(); )
            {
                LineSegment& horiLine = *it;
                horiLine.addEdgeHorizontal(router);
                horiLine.generateVisibilityEdgesFromBreakpointSet(router,
                        XDIM);
                it = _segments.erase(it);
            }
            _linesByPos.clear();
            _finishes.clear();
            _orderIters.clear();
        }

    private:
        struct Candidate
        {
            size_t order;
            SegmentList::iterator it;
            bool finished;
        };
        struct CandidateOrder
        {
            bool operator()(const Candidate& lhs, const Candidate& rhs) const
            {
                return lhs.order < rhs.order;
            }
        };
        typedef std::map<double, SegmentList::iterator> LineSegments;
        typedef std::map<double, LineSegments> SegmentLines;

        void removeLineEntry(SegmentList::iterator it, double beginKey)
        {
            SegmentLines::iterator lineIt = _linesByPos.find(it->pos);
            if (lineIt == _linesByPos.end())
            {
                return;
            }
            lineIt->second.erase(beginKey);
            if (lineIt->second.empty())
            {
                _linesByPos.erase(lineIt);
            }
        }

        void eraseSegment(SegmentList::iterator it, double oldBegin,
                double oldFinish)
        {
            removeLineEntry(it, oldBegin);
            _finishes.erase(std::make_pair(oldFinish, it->order));
            _segments.erase(it);
        }

        void updateLineEntry(SegmentList::iterator it, double oldBegin)
        {
            SegmentLines::iterator lineIt = _linesByPos.find(it->pos);
            if (lineIt == _linesByPos.end())
            {
                _linesByPos[it->pos][it->begin] = it;
                return;
            }
            lineIt->second.erase(oldBegin);
            lineIt->second[it->begin] = it;
        }

        SegmentList& _segments;
        SegmentLines _linesByPos;
        std::set<std::pair<double, size_t> > _finishes;
        std::vector<SegmentList::iterator> _orderIters;
};


// Index of the active shape nodes in a scanline for the visibility graph
// sweeps.  The old findFirstPointAboveAndBelow(), firstPointAbove/Below() and
// isInsideShape() walked the whole scanline for every shape/connection point
// event, which is quadratic in scenes with many shapes (Aksem #89).
//
// The index keeps the active shapes' min/max coordinates on the sweep
// dimension and an interval treap over their spans.  Queries reproduce the
// old results, including the traversal order used to update the overlapping
// limits in findFirstPointAboveAndBelow().
class ScanlineShapeIndex
{
    public:
        explicit ScanlineShapeIndex(size_t dim)
            : _dim(dim),
              _root(nullptr)
        {
        }

        ~ScanlineShapeIndex()
        {
            deleteTree(_root);
        }

        void insertShape(Node *node)
        {
            if (!node->v)
            {
                return;
            }
            _minByCoord[node->min[_dim]].insert(node);
            _maxByCoord[node->max[_dim]].insert(node);
            insertInterval(_root, node);
        }

        void removeShape(Node *node)
        {
            if (!node->v)
            {
                return;
            }
            eraseCoord(_minByCoord, node->min[_dim], node);
            eraseCoord(_maxByCoord, node->max[_dim], node);
            eraseInterval(_root, node);
        }

        double firstPointAbove(Node *point)
        {
            const size_t altDim = (_dim + 1) % 2;
            std::map<double, std::set<const Node *> >::iterator it =
                    _maxByCoord.upper_bound(point->pos);
            while (it != _maxByCoord.begin())
            {
                --it;
                const std::set<const Node *>& bucket = it->second;
                for (std::set<const Node *>::const_iterator curr =
                        bucket.begin(); curr != bucket.end(); ++curr)
                {
                    if (!CmpNodePos()(*curr, point))
                    {
                        continue;
                    }
                    const bool inLineWithEdge =
                            (point->min[altDim] == (*curr)->min[altDim]) ||
                            (point->min[altDim] == (*curr)->max[altDim]);
                    if (!inLineWithEdge)
                    {
                        return it->first;
                    }
                }
            }
            return -DBL_MAX;
        }

        double firstPointBelow(Node *point)
        {
            const size_t altDim = (_dim + 1) % 2;
            std::map<double, std::set<const Node *> >::iterator it =
                    _minByCoord.lower_bound(point->pos);
            while (it != _minByCoord.end())
            {
                const std::set<const Node *>& bucket = it->second;
                for (std::set<const Node *>::const_iterator curr =
                        bucket.begin(); curr != bucket.end(); ++curr)
                {
                    if (!CmpNodePos()(point, *curr))
                    {
                        continue;
                    }
                    const bool inLineWithEdge =
                            (point->min[altDim] == (*curr)->min[altDim]) ||
                            (point->min[altDim] == (*curr)->max[altDim]);
                    if (!inLineWithEdge)
                    {
                        return it->first;
                    }
                }
                ++it;
            }
            return DBL_MAX;
        }

        bool isInsideShape(Node *point) const
        {
            return stabStrict(_root, point->pos);
        }

        void findFirstPointAboveAndBelow(Node *v, const double linePos,
                double& firstAbovePos, double& firstBelowPos,
                double& lastAbovePos, double& lastBelowPos) const
        {
            firstAbovePos = -DBL_MAX;
            firstBelowPos = DBL_MAX;
            lastAbovePos = v->max[_dim];
            lastBelowPos = v->min[_dim];

            // Largest max coordinate <= v's min coordinate, excluding v.
            std::map<double, std::set<const Node *> >::const_iterator maxIt =
                    _maxByCoord.upper_bound(v->min[_dim]);
            while (maxIt != _maxByCoord.begin())
            {
                --maxIt;
                for (std::set<const Node *>::const_iterator curr =
                        maxIt->second.begin(); curr != maxIt->second.end();
                        ++curr)
                {
                    if (*curr != v)
                    {
                        firstAbovePos = maxIt->first;
                        break;
                    }
                }
                if (firstAbovePos != -DBL_MAX)
                {
                    break;
                }
            }

            // Smallest min coordinate >= v's max coordinate, excluding v.
            std::map<double, std::set<const Node *> >::const_iterator minIt =
                    _minByCoord.lower_bound(v->max[_dim]);
            while (minIt != _minByCoord.end())
            {
                for (std::set<const Node *>::const_iterator curr =
                        minIt->second.begin(); curr != minIt->second.end();
                        ++curr)
                {
                    if (*curr != v)
                    {
                        firstBelowPos = minIt->first;
                        break;
                    }
                }
                if (firstBelowPos != DBL_MAX)
                {
                    break;
                }
                ++minIt;
            }

            // Overlapping shapes, in the same order as walking the scanline's
            // firstAbove chain then its firstBelow chain.
            std::vector<Node *> overlaps;
            collectOverlaps(_root, v->min[_dim], v->max[_dim], overlaps);
            for (size_t i = 0; i < overlaps.size(); )
            {
                if (overlaps[i] == v)
                {
                    overlaps.erase(overlaps.begin() + i);
                }
                else
                {
                    ++i;
                }
            }
            OverlapOrder order(v);
            std::sort(overlaps.begin(), overlaps.end(), order);

            const size_t altDim = (_dim + 1) % 2;
            for (size_t i = 0; i < overlaps.size(); ++i)
            {
                Node *curr = overlaps[i];
                const bool eventsAtSamePos =
                        (((linePos == v->max[altDim]) &&
                          (linePos == curr->max[altDim])) ||
                         ((linePos == v->min[altDim]) &&
                          (linePos == curr->min[altDim])));
                if (eventsAtSamePos)
                {
                    continue;
                }
                if (v->isShapeInShape(curr))
                {
                    lastAbovePos = std::max(curr->max[_dim], lastAbovePos);
                    lastBelowPos = std::min(curr->min[_dim], lastBelowPos);
                }
                else
                {
                    lastAbovePos = std::min(curr->min[_dim], lastAbovePos);
                    lastBelowPos = std::max(curr->max[_dim], lastBelowPos);
                }
            }
        }

    private:
        struct IntervalNode
        {
            IntervalNode(Node *s, double startCoord, double finishCoord,
                    uint64_t prio)
                : shape(s),
                  start(startCoord),
                  finish(finishCoord),
                  maxEnd(finishCoord),
                  minStart(startCoord),
                  priority(prio),
                  left(nullptr),
                  right(nullptr)
            {
            }

            Node *shape;
            double start;
            double finish;
            double maxEnd;
            double minStart;
            uint64_t priority;
            IntervalNode *left;
            IntervalNode *right;
        };

        struct OverlapOrder
        {
            explicit OverlapOrder(const Node *self)
                : self(self)
            {
            }

            bool operator()(const Node *lhs, const Node *rhs) const
            {
                const bool lhsAbove = CmpNodePos()(lhs, self);
                const bool rhsAbove = CmpNodePos()(rhs, self);
                if (lhsAbove != rhsAbove)
                {
                    return lhsAbove;
                }
                if (lhsAbove)
                {
                    // firstAbove is walked from nearest to furthest.
                    return CmpNodePos()(rhs, lhs);
                }
                return CmpNodePos()(lhs, rhs);
            }

            const Node *self;
        };

        static void eraseCoord(
                std::map<double, std::set<const Node *> >& coords,
                double coord, const Node *node)
        {
            std::map<double, std::set<const Node *> >::iterator it =
                    coords.find(coord);
            if (it == coords.end())
            {
                return;
            }
            it->second.erase(node);
            if (it->second.empty())
            {
                coords.erase(it);
            }
        }

        bool lessNode(const Node *lhs, const Node *rhs) const
        {
            if (lhs->min[_dim] != rhs->min[_dim])
            {
                return lhs->min[_dim] < rhs->min[_dim];
            }
            return std::less<const Node *>()(lhs, rhs);
        }

        static uint64_t hashPriority(const Node *node)
        {
            uint64_t x = (uint64_t)(uintptr_t)node;
            x += 0x9e3779b97f4a7c15ULL;
            x = (x ^ (x >> 30)) * 0xbf58476d1ce4e5b9ULL;
            x = (x ^ (x >> 27)) * 0x94d049bb133111ebULL;
            return x ^ (x >> 31);
        }

        void pull(IntervalNode *node) const
        {
            node->maxEnd = node->finish;
            node->minStart = node->start;
            if (node->left)
            {
                node->maxEnd = std::max(node->maxEnd, node->left->maxEnd);
                node->minStart = std::min(node->minStart,
                        node->left->minStart);
            }
            if (node->right)
            {
                node->maxEnd = std::max(node->maxEnd, node->right->maxEnd);
                node->minStart = std::min(node->minStart,
                        node->right->minStart);
            }
        }

        void split(IntervalNode *node, Node *shape, IntervalNode *&left,
                IntervalNode *&right)
        {
            if (!node)
            {
                left = right = nullptr;
                return;
            }
            if (lessNode(node->shape, shape))
            {
                split(node->right, shape, node->right, right);
                left = node;
                pull(left);
            }
            else
            {
                split(node->left, shape, left, node->left);
                right = node;
                pull(right);
            }
        }

        void insertInterval(IntervalNode *&node, Node *shape)
        {
            if (!node)
            {
                node = new IntervalNode(shape, shape->min[_dim],
                        shape->max[_dim], hashPriority(shape));
                return;
            }
            const uint64_t priority = hashPriority(shape);
            if (priority > node->priority)
            {
                IntervalNode *left = nullptr;
                IntervalNode *right = nullptr;
                split(node, shape, left, right);
                node = new IntervalNode(shape, shape->min[_dim],
                        shape->max[_dim], priority);
                node->left = left;
                node->right = right;
                pull(node);
                return;
            }
            if (lessNode(shape, node->shape))
            {
                insertInterval(node->left, shape);
            }
            else
            {
                insertInterval(node->right, shape);
            }
            pull(node);
        }

        IntervalNode *merge(IntervalNode *left, IntervalNode *right)
        {
            if (!left)
            {
                return right;
            }
            if (!right)
            {
                return left;
            }
            if (left->priority > right->priority)
            {
                left->right = merge(left->right, right);
                pull(left);
                return left;
            }
            right->left = merge(left, right->left);
            pull(right);
            return right;
        }

        void eraseInterval(IntervalNode *&node, Node *shape)
        {
            if (!node)
            {
                return;
            }
            if (node->shape == shape)
            {
                IntervalNode *old = node;
                node = merge(node->left, node->right);
                old->left = old->right = nullptr;
                delete old;
                return;
            }
            if (lessNode(shape, node->shape))
            {
                eraseInterval(node->left, shape);
            }
            else
            {
                eraseInterval(node->right, shape);
            }
            if (node)
            {
                pull(node);
            }
        }

        void collectOverlaps(IntervalNode *node, double low, double high,
                std::vector<Node *>& overlaps) const
        {
            if (!node || (node->maxEnd <= low) || (node->minStart >= high))
            {
                return;
            }
            if ((node->start < high) && (node->finish > low))
            {
                overlaps.push_back(node->shape);
            }
            collectOverlaps(node->left, low, high, overlaps);
            collectOverlaps(node->right, low, high, overlaps);
        }

        bool stabStrict(IntervalNode *node, double position) const
        {
            if (!node || (node->maxEnd <= position) ||
                    (node->minStart >= position))
            {
                return false;
            }
            if ((node->start < position) && (position < node->finish))
            {
                return true;
            }
            return stabStrict(node->left, position) ||
                    stabStrict(node->right, position);
        }

        void deleteTree(IntervalNode *node)
        {
            if (!node)
            {
                return;
            }
            deleteTree(node->left);
            deleteTree(node->right);
            delete node;
        }

        size_t _dim;
        std::map<double, std::set<const Node *> > _minByCoord;
        std::map<double, std::set<const Node *> > _maxByCoord;
        IntervalNode *_root;
};


// Processes an event for the vertical sweep used for computing the static
// orthogonal visibility graph.  This adds possible horizontal visibility
// segments to the segments list.
// The first pass is adding the event to the scanline, the second is for
// processing the event and the third for removing it from the scanline.
static void processEventVert(Router *router, NodeSet& scanline,
        ScanlineShapeIndex& shapeIndex, SegmentListWrapper& segments,
        Event *e, unsigned int pass)
{
    Node *v = e->v;

    if ( ((pass == 1) && (e->type == Open)) ||
         ((pass == 2) && (e->type == ConnPoint)) )
    {
        std::pair<NodeSet::iterator, bool> result = scanline.insert(v);
        v->iter = result.first;
        COLA_ASSERT(result.second);

        NodeSet::iterator it = v->iter;
        // Work out neighbours
        if (it != scanline.begin())
        {
            Node *u = *(--it);
            v->firstAbove = u;
            u->firstBelow = v;
        }
        it = v->iter;
        if (++it != scanline.end())
        {
            Node *u = *it;
            v->firstBelow = u;
            u->firstAbove = v;
        }
        if ((pass == 1) && (e->type == Open))
        {
            shapeIndex.insertShape(v);
        }
    }

    if (pass == 2)
    {
        if ((e->type == Open) || (e->type == Close))
        {
            // Only difference between Open and Close is whether the line
            // segments are at the top or bottom of the shape.  Decide here.
            double lineY = (e->type == Open) ? v->min[YDIM] : v->max[YDIM];

            // Shape edge positions.
            double minShape = v->min[XDIM];
            double maxShape = v->max[XDIM];
            // As far as we can see.
            double minLimit, maxLimit;
            double minLimitMax, maxLimitMin;
            shapeIndex.findFirstPointAboveAndBelow(v, lineY, minLimit,
                    maxLimit, minLimitMax, maxLimitMin);

            // Insert possible visibility segments.
            if (minLimitMax >= maxLimitMin)
            {
                // These vertices represent the shape corners.
                VertInf *vI1 = new VertInf(router, dummyOrthogShapeID,
                            Point(minShape, lineY));
                VertInf *vI2 = new VertInf(router, dummyOrthogShapeID,
                            Point(maxShape, lineY));

                // There are no overlapping shapes, so give full visibility.
                if (minLimit < minShape)
                {
                    segments.insert(LineSegment(minLimit, minShape, lineY,
                                true, nullptr, vI1));
                }
                segments.insert(LineSegment(minShape, maxShape, lineY,
                            true, vI1, vI2));
                if (maxShape < maxLimit)
                {
                    segments.insert(LineSegment(maxShape, maxLimit, lineY,
                                true, vI2, nullptr));
                }
            }
            else
            {
                // There are overlapping shapes along this shape edge.
                if ((minLimitMax > minLimit) && (minLimitMax >= minShape))
                {
                    LineSegment *line = segments.insert(
                            LineSegment(minLimit, minLimitMax, lineY, true));
                    // Shape corner:
                    VertInf *vI1 = new VertInf(router, dummyOrthogShapeID,
                                Point(minShape, lineY));
                    line->insertVert(vI1);
                }
                if ((maxLimitMin < maxLimit) && (maxLimitMin <= maxShape))
                {
                    LineSegment *line = segments.insert(
                            LineSegment(maxLimitMin, maxLimit, lineY, true));
                    // Shape corner:
                    VertInf *vI2 = new VertInf(router, dummyOrthogShapeID,
                                Point(maxShape, lineY));
                    line->insertVert(vI2);
                }
            }
        }
        else if (e->type == ConnPoint)
        {
            // Connection point.
            VertInf *centreVert = e->v->c;
            Point& cp = centreVert->point;

            // As far as we can see.
            double minLimit = shapeIndex.firstPointAbove(v);
            double maxLimit = shapeIndex.firstPointBelow(v);
            bool inShape = shapeIndex.isInsideShape(v);

            // Insert if we have visibility in that direction and the segment
            // length is greater than zero.
            LineSegment *line1 = nullptr, *line2 = nullptr;
            if ((centreVert->visDirections & ConnDirLeft) && (minLimit < cp.x))
            {
                line1 = segments.insert(LineSegment(minLimit, cp.x, e->pos,
                        true, nullptr, centreVert));
            }
            if ((centreVert->visDirections & ConnDirRight) && (cp.x < maxLimit))
            {
                line2 = segments.insert(LineSegment(cp.x, maxLimit, e->pos,
                        true, centreVert, nullptr));
                // If there was a line1, then we just merged with it, so
                // that pointer will be invalid (and now unnecessary).
                line1 = nullptr;
            }
            if (!line1 && !line2)
            {
                // Add a point segment for the centre point.
                segments.insert(LineSegment(cp.x, e->pos, centreVert));
            }

            if (!inShape)
            {
                // This is not contained within a shape so add a normal
                // visibility graph point here too (since paths won't route
                // *through* connector endpoint vertices).
                if (line1 || line2)
                {
                    VertInf *cent = new VertInf(router, dummyOrthogID, cp);
                    if (line1)
                    {
                        line1->insertVert(cent);
                    }
                    if (line2)
                    {
                        line2->insertVert(cent);
                    }
                }
            }
        }
    }

    if ( ((pass == 3) && (e->type == Close)) ||
         ((pass == 2) && (e->type == ConnPoint)) )
    {
        // Clean up neighbour pointers.
        Node *l = v->firstAbove, *r = v->firstBelow;
        if (l != nullptr)
        {
            l->firstBelow = v->firstBelow;
        }
        if (r != nullptr)
        {
            r->firstAbove = v->firstAbove;
        }

        if (e->type == ConnPoint)
        {
            scanline.erase(v->iter);
            delete v;
        }
        else  // if (e->type == Close)
        {
            shapeIndex.removeShape(v);
            size_t result;
            result = scanline.erase(v);
            COLA_ASSERT(result == 1);
            COLA_UNUSED(result);  // Avoid warning.
            delete v;
        }
    }
}


// Processes an event for the vertical sweep used for computing the static
// orthogonal visibility graph.  This adds possible vertical visibility
// segments to the segments list.
// The first pass is adding the event to the scanline, the second is for
// processing the event and the third for removing it from the scanline.
static void processEventHori(Router *router, NodeSet& scanline,
        ScanlineShapeIndex& shapeIndex, SegmentListWrapper& segments,
        Event *e, unsigned int pass)
{
    Node *v = e->v;

    if ( ((pass == 1) && (e->type == Open)) ||
         ((pass == 2) && (e->type == ConnPoint)) )
    {
        std::pair<NodeSet::iterator, bool> result = scanline.insert(v);
        v->iter = result.first;
        COLA_ASSERT(result.second);

        NodeSet::iterator it = v->iter;
        // Work out neighbours
        if (it != scanline.begin())
        {
            Node *u = *(--it);
            v->firstAbove = u;
            u->firstBelow = v;
        }
        it = v->iter;
        if (++it != scanline.end())
        {
            Node *u = *it;
            v->firstBelow = u;
            u->firstAbove = v;
        }
        if ((pass == 1) && (e->type == Open))
        {
            shapeIndex.insertShape(v);
        }
    }

    if (pass == 2)
    {
        if ((e->type == Open) || (e->type == Close))
        {
            // Only difference between Open and Close is whether the line
            // segments are at the left or right of the shape.  Decide here.
            double lineX = (e->type == Open) ? v->min[XDIM] : v->max[XDIM];

            // Shape edge positions.
            double minShape = v->min[YDIM];
            double maxShape = v->max[YDIM];
            // As far as we can see.
            double minLimit, maxLimit;
            // minLimitMax - minimal Y value below the shape, if shape has no neighbours below, it's Y value of line below the bottom side of this shape
            // maxLimitMin - maximal Y value above the shape
            double minLimitMax, maxLimitMin;

            shapeIndex.findFirstPointAboveAndBelow(v, lineX, minLimit,
                    maxLimit, minLimitMax, maxLimitMin);

            if (minLimitMax >= maxLimitMin)
            {
                LineSegment *line = segments.insert(
                        LineSegment(minLimit, maxLimit, lineX));

                // Shape corners:
                VertInf *vI1 = new VertInf(router, dummyOrthogShapeID,
                        Point(lineX, minShape));
                VertInf *vI2 = new VertInf(router, dummyOrthogShapeID,
                        Point(lineX, maxShape));
                line->insertVert(vI1);
                line->insertVert(vI2);
            }
            else
            {
                if ((minLimitMax > minLimit) && (minLimitMax >= minShape))
                {
                    LineSegment *line = segments.insert(
                            LineSegment(minLimit, minLimitMax, lineX));

                    // Shape corner:
                    VertInf *vI1 = new VertInf(router, dummyOrthogShapeID,
                                Point(lineX, minShape));
                    line->insertVert(vI1);
                }
                if ((maxLimitMin < maxLimit) && (maxLimitMin <= maxShape))
                {
                    LineSegment *line = segments.insert(
                            LineSegment(maxLimitMin, maxLimit, lineX));

                    // Shape corner:
                    VertInf *vI2 = new VertInf(router, dummyOrthogShapeID,
                                Point(lineX, maxShape));
                    line->insertVert(vI2);
                }
            }
        }
        else if (e->type == ConnPoint)
        {
            // Connection point.
            VertInf *centreVert = e->v->c;
            Point& cp = centreVert->point;

            // As far as we can see.
            double minLimit = shapeIndex.firstPointAbove(v);
            double maxLimit = shapeIndex.firstPointBelow(v);

            // Insert if we have visibility in that direction and the segment
            // length is greater than zero.
            if ((centreVert->visDirections & ConnDirUp) && (minLimit < cp.y))
            {
                segments.insert(LineSegment(minLimit, cp.y, e->pos));
            }

            if ((centreVert->visDirections & ConnDirDown) && (cp.y < maxLimit))
            {
                segments.insert(LineSegment(cp.y, maxLimit, e->pos));
            }
        }
    }

    if ( ((pass == 3) && (e->type == Close)) ||
         ((pass == 2) && (e->type == ConnPoint)) )
    {
        // Clean up neighbour pointers.
        Node *l = v->firstAbove, *r = v->firstBelow;
        if (l != nullptr)
        {
            l->firstBelow = v->firstBelow;
        }
        if (r != nullptr)
        {
            r->firstAbove = v->firstAbove;
        }

        if (e->type == ConnPoint)
        {
            scanline.erase(v->iter);
            delete v;
        }
        else  // if (e->type == Close)
        {
            shapeIndex.removeShape(v);
            size_t result;
            result = scanline.erase(v);
            COLA_ASSERT(result == 1);
            COLA_UNUSED(result);  // Avoid warning.
            delete v;
        }
    }
}

// Correct visibility for pins or connector endpoints on the leading or
// trailing edge of the visibility graph which may only have visibility in
// the outward direction where there will not be a possible path.
void fixConnectionPointVisibilityOnOutsideOfVisibilityGraph(Event **events,
        size_t totalEvents, ConnDirFlags addedVisibility)
{
    if (totalEvents > 0)
    {
        double firstPos = events[0]->pos;
        size_t index = 0;
        while (index < totalEvents)
        {
            if (events[index]->pos > firstPos)
            {
                break;
            }

            if (events[index]->v->c)
            {
                events[index]->v->c->visDirections |= addedVisibility;
            }
            ++index;
        }
        index = 0;
        double lastPos = events[totalEvents - 1]->pos;
        while (index < totalEvents)
        {
            size_t revIndex = totalEvents - 1 - index;
            if (events[revIndex]->pos < lastPos)
            {
                break;
            }

            if (events[revIndex]->v->c)
            {
                events[revIndex]->v->c->visDirections |= addedVisibility;
            }
            ++index;
        }
    }
}

// Returns the sides of the scene beyond which a checkpoint needs room to
// turn: for each side among the two of `dim` (ConnDirUp and ConnDirDown for
// YDIM, ConnDirLeft and ConnDirRight for XDIM), whether an orthogonal
// connector without a fixed route has a checkpoint on the scene's outermost
// line on that side (`minPos` or `maxPos`, ties included) whose arrival or
// departure is restricted to directions that include the side.
static ConnDirFlags sidesNeedingRoomBeyondCheckpoints(Router *router,
        size_t dim, double minPos, double maxPos)
{
    const ConnDirFlags minSide = (dim == YDIM) ? ConnDirUp : ConnDirLeft;
    const ConnDirFlags maxSide = (dim == YDIM) ? ConnDirDown : ConnDirRight;
    ConnDirFlags sides = ConnDirNone;
    for (ConnRefList::const_iterator it = router->connRefs.begin();
            it != router->connRefs.end(); ++it)
    {
        // Polyline routes don't use the orthogonal graph, a fixed route
        // isn't searched, and a line beyond the scene can change other
        // orthogonal routes (a way around a cluster, for example).
        if (((*it)->routingType() != ConnType_Orthogonal) ||
                (*it)->hasFixedRoute())
        {
            continue;
        }
        const std::vector<Checkpoint> checkpoints =
                (*it)->routingCheckpoints();
        for (size_t i = 0; i < checkpoints.size(); ++i)
        {
            const Checkpoint& checkpoint = checkpoints[i];
            // ConnRef::generateCheckpointsPath() restricts a direction
            // set only when it isn't ConnDirAll.
            ConnDirFlags restricted = ConnDirNone;
            if (checkpoint.arrivalDirections != ConnDirAll)
            {
                restricted |= checkpoint.arrivalDirections;
            }
            if (checkpoint.departureDirections != ConnDirAll)
            {
                restricted |= checkpoint.departureDirections;
            }
            const double pos = checkpoint.point[dim];
            if ((restricted & minSide) && (pos <= minPos))
            {
                sides |= minSide;
            }
            if ((restricted & maxSide) && (pos >= maxPos))
            {
                sides |= maxSide;
            }
        }
    }
    return sides;
}

// Returns the position of the line added for
// sidesNeedingRoomBeyondCheckpoints() beyond `outermost`, the scene's
// outermost position on one side: before it for `sign` -1, after it for 1.
// It lies idealNudgingDistance beyond, or 1 beyond when that parameter is 0
// or puts the line within VertInf::directionEpsilon of `outermost` (a tiny
// spacing, or one lost to rounding at large coordinates): there the
// checkpoint's vertex would see the line in no direction, and get no edge to
// it. From 2^53 (about 9e15), 1 is rounded too: to 2, so that the line lies
// 2 beyond, or to 0. Then it returns `outermost`, and the caller adds no
// line: there is no room to give, and a second line at the same position
// would break the order of the segment list (LineSegment::operator<()
// asserts on it).
static double roomLinePosition(Router *router, double outermost, double sign)
{
    // The spacing users chose between parallel segments, so that the turn
    // looks like the gap between two routes. It is never negative:
    // Router::setRoutingParameter() replaces a negative value with 4.
    const double gap = router->routingParameter(idealNudgingDistance);
    const double pos = outermost + (sign * gap);
    if (std::fabs(pos - outermost) > VertInf::directionEpsilon)
    {
        return pos;
    }
    return outermost + sign;
}

extern void generateStaticOrthogonalVisGraph(Router *router)
{
    const size_t n = router->m_obstacles.size();
    const unsigned cpn = router->vertices.connsSize();
    // Set up the events for the vertical sweep.
    size_t totalEvents = (2 * n) + cpn;
    Event **events = new Event*[totalEvents];
    unsigned ctr = 0;
    ObstacleList::iterator obstacleIt = router->m_obstacles.begin();
    for (unsigned i = 0; i < n; i++)
    {
        Obstacle *obstacle = *obstacleIt;
#ifndef PAPER
        JunctionRef *junction = dynamic_cast<JunctionRef *> (obstacle);
        if (junction && (! junction->positionFixed() ||
                junction->m_hidden_from_visibility_graph))
        {
            // Junctions that are free to move are not treated as obstacles.
            // Old junctions of hyperedges being rerouted are left out too
            // (Aksem #48).
            ++obstacleIt;
            totalEvents -= 2;
            continue;
        }
#endif

        Box bbox = obstacle->routingBox();
        double midX = bbox.min.x + ((bbox.max.x - bbox.min.x) / 2);
        Node *v = new Node(obstacle, midX);
        events[ctr++] = new Event(Open, v, bbox.min.y);
        events[ctr++] = new Event(Close, v, bbox.max.y);

        ++obstacleIt;
    }

#ifdef DEBUGHANDLER
    if (router->debugHandler())
    {
        std::vector<Box> obstacleBoxes;
        obstacleIt = router->m_obstacles.begin();
        for (unsigned i = 0; i < n; i++)
        {
            Obstacle *obstacle = *obstacleIt;
            JunctionRef *junction = dynamic_cast<JunctionRef *> (obstacle);
            if (junction && ! junction->positionFixed())
            {
                // Junctions that are free to move are not treated as obstacles.
                ++obstacleIt;
                continue;
            }
            Box bbox = obstacle->routingBox();
            obstacleBoxes.push_back(bbox);
            ++obstacleIt;
        }
        router->debugHandler()->updateObstacleBoxes(obstacleBoxes);
    }
#endif

    for (VertInf *curr = router->vertices.connsBegin();
            curr && (curr != router->vertices.shapesBegin());
            curr = curr->lstNext)
    {
        if (curr->visDirections == ConnDirNone)
        {
            // This is a connector endpoint that is attached to a connection
            // pin on a shape, so it doesn't need to be given visibility.
            // Thus, skip it and record that there is one less total event.
            --totalEvents;
            continue;
        }
        Point& point = curr->point;

        Node *v = new Node(curr, point.x);
        events[ctr++] = new Event(ConnPoint, v, point.y);
    }
    qsort((Event*)events, (size_t) totalEvents, sizeof(Event*), compare_events);

    // Correct visibility for pins or connector endpoints on the leading or
    // trailing edge of the visibility graph which may only have visibility in
    // the outward direction where there will not be a possible path.  We
    // fix this by giving them visibility left and right.
    fixConnectionPointVisibilityOnOutsideOfVisibilityGraph(events, totalEvents,
            (ConnDirLeft | ConnDirRight));

    // A checkpoint's ray toward a side gets a vertex only where a line of
    // the other dimension crosses it, and lines exist only through shape
    // edges and connection points. So a checkpoint with nothing beyond it
    // on a side it may leave toward or arrive from has no edge on that side
    // (issue #75). Each sweep adds one line beyond the scene on such a
    // side: the line spans the scene, so it crosses the checkpoint's ray and
    // the outer lines of the scene, and the route can turn there and come
    // back. Every orthogonal route is searched on this graph, so other routes
    // can take a line too (around a cluster, for example). That is why the
    // lines are added only where a checkpoint needs them: a frame around
    // every scene would change routes and hyperedge trees in scenes without
    // such a checkpoint. Widening the checkpoint's visibility, as the fix
    // above does for endpoints, would ignore the direction the caller asked
    // for.
    ConnDirFlags roomSides = ConnDirNone;
    double minEventPos = 0, maxEventPos = 0;
    if (totalEvents > 0)
    {
        minEventPos = events[0]->pos;
        maxEventPos = events[totalEvents - 1]->pos;
        roomSides = sidesNeedingRoomBeyondCheckpoints(router, YDIM,
                minEventPos, maxEventPos);
    }

    // Process the vertical sweep -- creating candidate horizontal edges.
    // We do multiple passes over sections of the list, so we can add relevant
    // entries to the scanline that might follow, before processing them.
    SegmentListWrapper segments;
    NodeSet scanline;
    ScanlineShapeIndex shapeIndex(XDIM);
    double thisPos = (totalEvents > 0) ? events[0]->pos : 0;
    unsigned int posStartIndex = 0;
    unsigned int posFinishIndex = 0;
    for (unsigned i = 0; i <= totalEvents; ++i)
    {
        // Progress reporting and continuation check.
        router->performContinuationCheck(
                TransactionPhaseOrthogonalVisibilityGraphScanX,
                i, totalEvents);

        // If we have finished the current scanline or all events, then we
        // process the events on the current scanline in a couple of passes.
        if ((i == totalEvents) || (events[i]->pos != thisPos))
        {
            posFinishIndex = i;
            for (int pass = 2; pass <= 3; ++pass)
            {
                for (unsigned j = posStartIndex; j < posFinishIndex; ++j)
                {
                    processEventVert(router, scanline, shapeIndex, segments,
                            events[j], pass);
                }
            }

            if (i == totalEvents)
            {
                // We have cleaned up, so we can now break out of loop.
                break;
            }

            thisPos = events[i]->pos;
            posStartIndex = i;
        }

        // Do the first sweep event handling -- building the correct
        // structure of the scanline.
        const int pass = 1;
        processEventVert(router, scanline, shapeIndex, segments, events[i],
                pass);
    }
    COLA_ASSERT(scanline.size() == 0);
    for (unsigned i = 0; i < totalEvents; ++i)
    {
        delete events[i];
    }

    // Lines that span the scene: they lie outside it, so they can't overlap
    // a line of the sweep and don't need SegmentListWrapper::insert().
    if (roomSides & ConnDirUp)
    {
        const double pos = roomLinePosition(router, minEventPos, -1);
        if (pos != minEventPos)
        {
            segments.list().push_back(LineSegment(-DBL_MAX, DBL_MAX, pos));
        }
    }
    if (roomSides & ConnDirDown)
    {
        const double pos = roomLinePosition(router, maxEventPos, 1);
        if (pos != maxEventPos)
        {
            segments.list().push_back(LineSegment(-DBL_MAX, DBL_MAX, pos));
        }
    }

    segments.sort();
    HorizontalSegmentIndex horizontalSegments(segments.list());
    // DEBUG HELPER: here you can check horizontal lines, see `segments` variable

    // Set up the events for the horizontal sweep.
    SegmentListWrapper vertSegments;
    ctr = 0;
    obstacleIt = router->m_obstacles.begin();
    for (unsigned i = 0; i < n; i++)
    {
        Obstacle *obstacle = *obstacleIt;
#ifndef PAPER
        JunctionRef *junction = dynamic_cast<JunctionRef *> (obstacle);
        if (junction && (! junction->positionFixed() ||
                junction->m_hidden_from_visibility_graph))
        {
            // Junctions that are free to move are not treated as obstacles.
            // Old junctions of hyperedges being rerouted are left out too
            // (Aksem #48).
            ++obstacleIt;
            continue;
        }
#endif
        Box bbox = obstacle->routingBox();
        double midY = bbox.min.y + ((bbox.max.y - bbox.min.y) / 2);
        Node *v = new Node(obstacle, midY);
        events[ctr++] = new Event(Open, v, bbox.min.x);
        events[ctr++] = new Event(Close, v, bbox.max.x);

        ++obstacleIt;
    }
    for (VertInf *curr = router->vertices.connsBegin();
            curr && (curr != router->vertices.shapesBegin());
            curr = curr->lstNext)
    {
        if (curr->visDirections == ConnDirNone)
        {
            // This is a connector endpoint that is attached to a connection
            // pin on a shape, so it doesn't need to be given visibility.
            // Thus, skip it.
            continue;
        }
        Point& point = curr->point;

        Node *v = new Node(curr, point.y);
        events[ctr++] = new Event(ConnPoint, v, point.x);
    }
    qsort((Event*)events, (size_t) totalEvents, sizeof(Event*), compare_events);

    // Correct visibility for pins or connector endpoints on the leading or
    // trailing edge of the visibility graph which may only have visibility in
    // the outward direction where there will not be a possible path.  We
    // fix this by giving them visibility up and down.
    fixConnectionPointVisibilityOnOutsideOfVisibilityGraph(events, totalEvents,
            (ConnDirUp | ConnDirDown));

    // The vertical lines beyond checkpoints that need room (see the vertical
    // sweep). They are intersected with the horizontal segments in sweep
    // order: the left one before every event, the right one after.
    roomSides = ConnDirNone;
    if (totalEvents > 0)
    {
        minEventPos = events[0]->pos;
        maxEventPos = events[totalEvents - 1]->pos;
        roomSides = sidesNeedingRoomBeyondCheckpoints(router, XDIM,
                minEventPos, maxEventPos);
    }
    // The checkpoint that needs the line has a horizontal ray toward it, so
    // the list isn't empty and the line crosses at least that ray.
    const double leftRoomPos = roomLinePosition(router, minEventPos, -1);
    if ((roomSides & ConnDirLeft) && !segments.list().empty() &&
            (leftRoomPos != minEventPos))
    {
        LineSegment roomLine(-DBL_MAX, DBL_MAX, leftRoomPos);
        horizontalSegments.intersect(router, roomLine);
    }

    // Process the horizontal sweep -- creating vertical visibility edges.
    ScanlineShapeIndex horizontalShapeIndex(YDIM);
    thisPos = (totalEvents > 0) ? events[0]->pos : 0;
    posStartIndex = 0;
    for (unsigned i = 0; i <= totalEvents; ++i)
    {
        // Progress reporting and continuation check.
        router->performContinuationCheck(
                TransactionPhaseOrthogonalVisibilityGraphScanY,
                i, totalEvents);

        // If we have finished the current scanline or all events, then we
        // process the events on the current scanline in a couple of passes.
        if ((i == totalEvents) || (events[i]->pos != thisPos))
        {
            posFinishIndex = i;
            for (int pass = 2; pass <= 3; ++pass)
            {
                for (unsigned j = posStartIndex; j < posFinishIndex; ++j)
                {
                    // DEBUG HELPER: create vertical lines
                    processEventHori(router, scanline, horizontalShapeIndex,
                            vertSegments, events[j], pass);
                }
            }

            // Process the merged line segments.
            vertSegments.sort();
            for (SegmentList::iterator curr = vertSegments.list().begin();
                    curr != vertSegments.list().end(); ++curr)
            {
                horizontalSegments.intersect(router, *curr);
            }
            vertSegments.clear();

            if (i == totalEvents)
            {
                // We have cleaned up, so we can now break out of loop.
                break;
            }

            thisPos = events[i]->pos;
            posStartIndex = i;
        }

        // Do the first sweep event handling -- building the correct
        // structure of the scanline.
        const int pass = 1;
        processEventHori(router, scanline, horizontalShapeIndex, vertSegments,
                events[i], pass);
    }
    COLA_ASSERT(scanline.size() == 0);
    for (unsigned i = 0; i < totalEvents; ++i)
    {
        delete events[i];
    }
    delete [] events;

    const double rightRoomPos = roomLinePosition(router, maxEventPos, 1);
    if ((roomSides & ConnDirRight) && !segments.list().empty() &&
            (rightRoomPos != maxEventPos))
    {
        LineSegment roomLine(-DBL_MAX, DBL_MAX, rightRoomPos);
        horizontalSegments.intersect(router, roomLine);
    }

    // Add portions of horizontal lines that are after the final vertical
    // position we considered.
    horizontalSegments.finalizeRemaining(router);
}


//============================================================================
//                           Path Adjustment code
//============================================================================


typedef std::pair<Point, Point> RectBounds;

static bool insideRectBounds(const Point& point, const RectBounds& rectBounds)
{
    Point zero(0, 0);
    if ((rectBounds.first == zero) && (rectBounds.second == zero))
    {
        // We can't be inside the invalid rectangle.
        return false;
    }

    for (size_t i = 0; i < 2; ++i)
    {
        if (point[i] < rectBounds.first[i])
        {
            return false;
        }
        if (point[i] > rectBounds.second[i])
        {
            return false;
        }
    }
    return true;
}


static bool sameRoutePoint(const Point& a, const Point& b)
{
    return (std::fabs(a.x - b.x) <= 1e-6) &&
            (std::fabs(a.y - b.y) <= 1e-6);
}


static const ConnEnd *connEndAtPoint(
        const std::pair<ConnEnd, ConnEnd>& ends, const Point& point)
{
    const bool first = sameRoutePoint(ends.first.position(), point);
    const bool second = sameRoutePoint(ends.second.position(), point);
    if (first && !second)
    {
        return &ends.first;
    }
    if (second && !first)
    {
        return &ends.second;
    }
    return nullptr;
}


// Keep the segment next to a connector's final segment on the side of a
// directional end pin that the final segment approaches from, so nudging
// cannot put the neighbouring segment on the pin's coordinate and collapse
// the final segment into a zero-length segment from another side, or move
// it through the pin (Aksem #145).
static void constrainSegmentNearPin(double& minLim, double& maxLim,
        const double currentPos, const Point& pinPoint,
        const bool finalIsHorizontal, const ConnEnd& end)
{
    if ((end.type() != ConnEndShapePin) && (end.type() != ConnEndJunction))
    {
        return;
    }
    const ConnDirFlags dirs = end.directions();
    if ((dirs == ConnDirAll) || (dirs == ConnDirNone))
    {
        return;
    }

    const double pinCoord = finalIsHorizontal ? pinPoint.x : pinPoint.y;
    const ConnDirFlags lowDir =
            finalIsHorizontal ? ConnDirLeft : ConnDirUp;
    const ConnDirFlags highDir =
            finalIsHorizontal ? ConnDirRight : ConnDirDown;
    const bool lowAllowed = (dirs & lowDir) != 0;
    const bool highAllowed = (dirs & highDir) != 0;
    if (!lowAllowed && !highAllowed)
    {
        return;
    }

    double newMin = minLim;
    double newMax = maxLim;
    const double clearance = 0.001;
    if (currentPos < pinCoord)
    {
        if (!lowAllowed)
        {
            return;
        }
        newMax = std::min(newMax, pinCoord - clearance);
    }
    else if (currentPos > pinCoord)
    {
        if (!highAllowed)
        {
            return;
        }
        newMin = std::max(newMin, pinCoord + clearance);
    }
    else
    {
        return;
    }
    if (newMin <= newMax)
    {
        minLim = newMin;
        maxLim = newMax;
    }
}


static void buildOrthogonalNudgingSegments(Router *router,
        const size_t dim, ShiftSegmentList& segmentList)
{
    if (router->routingParameter(segmentPenalty) == 0)
    {
        // The nudging code assumes the routes are pretty optimal.  This will
        // only be true if a segment penalty is set, so just return if this
        // is not the case.
        return;
    }
    bool nudgeFinalSegments =
            router->routingOption(nudgeOrthogonalSegmentsConnectedToShapes);
    std::vector<RectBounds> shapeLimits;
    if (nudgeFinalSegments)
    {
        // If we're going to nudge final segments, then cache the shape
        // rectangles to save us rebuilding them multiple times.
        const size_t n = router->m_obstacles.size();
        shapeLimits = std::vector<RectBounds>(n);

        double zeroBufferDist = 0.0;

        ObstacleList::iterator obstacleIt = router->m_obstacles.begin();
        for (unsigned i = 0; i < n; i++)
        {
            ShapeRef *shape = dynamic_cast<ShapeRef *> (*obstacleIt);
            JunctionRef *junction = dynamic_cast<JunctionRef *> (*obstacleIt);
            if (shape)
            {
                // Take the real bounds of the shape
                Box bBox = shape->polygon().offsetBoundingBox(zeroBufferDist);
                shapeLimits[i] = std::make_pair(bBox.min, bBox.max);
            }
            else if (junction)
            {
                // Don't nudge segments attached to junctions,
                // so just use the junction position here.
                Point pos = junction->position();
                shapeLimits[i] = std::make_pair(pos, pos);
            }
            ++obstacleIt;
        }
    }

    size_t altDim = (dim + 1) % 2;
    // For each connector.
    for (ConnRefList::const_iterator curr = router->connRefs.begin();
            curr != router->connRefs.end(); ++curr)
    {
        if ((*curr)->routingType() != ConnType_Orthogonal)
        {
            continue;
        }
        Polygon& displayRoute = (*curr)->displayRoute();
        // Determine all line segments that we are interested in shifting.
        // We don't consider the first or last segment of a path.
        for (size_t i = 1; i < displayRoute.size(); ++i)
        {
            if (displayRoute.ps[i - 1][dim] == displayRoute.ps[i][dim])
            {
                // It's a segment in the dimension we are processing,
                size_t indexLow = i - 1;
                size_t indexHigh = i;
                if (displayRoute.ps[i - 1][altDim] ==
                        displayRoute.ps[i][altDim])
                {
                    // This is a zero length segment, so ignore it.
                    continue;
                }
                else if (displayRoute.ps[i - 1][altDim] >
                        displayRoute.ps[i][altDim])
                {
                    indexLow = i;
                    indexHigh = i - 1;
                }

                // Find the checkpoints on the current segment and the
                // checkpoints on the adjoining segments that aren't on
                // the corner (hence the +1 and -1 modifiers).
                std::vector<Point> checkpoints =
                        displayRoute.checkpointsOnSegment(i - 1);
                std::vector<Point> prevCheckpoints =
                        displayRoute.checkpointsOnSegment(i - 2, -1);
                std::vector<Point> nextCheckpoints =
                        displayRoute.checkpointsOnSegment(i, +1);
                bool hasCheckpoints = (checkpoints.size() > 0);
                if (hasCheckpoints && !nudgeFinalSegments)
                {
                    // This segment includes one of the routing
                    // checkpoints so we shouldn't shift it.
                    segmentList.push_back(new NudgingShiftSegment(
                            *curr, indexLow, indexHigh, dim));
                    continue;
                }

                double thisPos = displayRoute.ps[i][dim];

                if ((i == 1) || ((i + 1) == displayRoute.size()))
                {
                    // Is first or last segment of route.

                    if (nudgeFinalSegments)
                    {
                        // Determine available space for nudging these
                        // final segments.
                        double minLim = -CHANNEL_MAX;
                        double maxLim = CHANNEL_MAX;

                        // If the position of the opposite end of the
                        // attached segment is within the shape boundaries
                        // then we want to use this as an ideal position
                        // for the segment.

                        // Bitflags indicating whether this segment starts
                        // and/or ends in a shape.
                        unsigned int endsInShapes = 0;
                        // Also limit their movement to the edges of the
                        // shapes they begin or end within.
                        for (size_t k = 0; k < shapeLimits.size(); ++k)
                        {
                            double shapeMin = shapeLimits[k].first[dim];
                            double shapeMax = shapeLimits[k].second[dim];
                            if (insideRectBounds(displayRoute.ps[i - 1],
                                        shapeLimits[k]))
                            {
                                minLim = std::max(minLim, shapeMin);
                                maxLim = std::min(maxLim, shapeMax);
                                endsInShapes |= 0x01;
                            }
                            if (insideRectBounds(displayRoute.ps[i],
                                        shapeLimits[k]))
                            {
                                minLim = std::max(minLim, shapeMin);
                                maxLim = std::min(maxLim, shapeMax);
                                endsInShapes |= 0x10;
                            }
                        }

                        if ( endsInShapes == 0 )
                        {
                            // If the segment is not within a shape, then we
                            // should limit it's nudging buffer so we don't
                            // combine many unnecessary regions.
                            double pos = displayRoute.ps[i - 1][dim];
                            double freeConnBuffer = 15;
                            minLim = std::max(minLim, pos - freeConnBuffer);
                            maxLim = std::min(maxLim, pos + freeConnBuffer);
                        }

                        if ((minLim == maxLim) || (*curr)->hasFixedRoute())
                        {
                            // Fixed.
                            segmentList.push_back(new NudgingShiftSegment(*curr,
                                    indexLow, indexHigh, dim));
                        }
                        else
                        {
                            // Shiftable.
                            NudgingShiftSegment *segment = new NudgingShiftSegment(
                                    *curr, indexLow, indexHigh, false, false, dim,
                                    minLim, maxLim);
                            segment->finalSegment = true;
                            segment->endsInShape = (endsInShapes > 0);
                            if ((displayRoute.size() == 2) &&
                                    (endsInShapes == 0x11))
                            {
                                // This is a single segment connector bridging
                                // two shapes.  So, we want to try to keep the
                                // segment centred rather than shift it.
                                segment->singleConnectedSegment = true;
                            }
                            segmentList.push_back(segment);
                        }
                    }
                    else
                    {
                        // The first and last segment of a connector can't be
                        // shifted.  We call them fixed segments.
                        segmentList.push_back(new NudgingShiftSegment(*curr,
                               indexLow, indexHigh, dim));
                    }
                    continue;
                }


                // The segment probably has space to be shifted.
                double minLim = -CHANNEL_MAX;
                double maxLim = CHANNEL_MAX;

                // Constrain these segments by checkpoints along the
                // adjoining segments.  Ignore checkpoints at ends of
                // those segments.  XXX Perhaps this should not
                // affect the ideal centre position in the channel.
                for (size_t cp = 0; cp < nextCheckpoints.size(); ++cp)
                {
                    if (nextCheckpoints[cp][dim] < thisPos)
                    {
                        // Not at thisPoint, so constrain.
                        minLim = std::max(minLim, nextCheckpoints[cp][dim]);
                    }
                    else if (nextCheckpoints[cp][dim] > thisPos)
                    {
                        // Not at thisPoint, so constrain.
                        maxLim = std::min(maxLim, nextCheckpoints[cp][dim]);
                    }
                }
                for (size_t cp = 0; cp < prevCheckpoints.size(); ++cp)
                {
                    if (prevCheckpoints[cp][dim] < thisPos)
                    {
                        // Not at thisPoint, so constrain.
                        minLim = std::max(minLim, prevCheckpoints[cp][dim]);
                    }
                    else if (prevCheckpoints[cp][dim] > thisPos)
                    {
                        // Not at thisPoint, so constrain.
                        maxLim = std::min(maxLim, prevCheckpoints[cp][dim]);
                    }
                }

                bool isSBend = false;
                bool isZBend = false;

                if (checkpoints.empty())
                {
                    // Segments with checkpoints are held in place, but for
                    // other segments, we should limit their movement based
                    // on the limits of the segments at either end.

                    double prevPos = displayRoute.ps[i - 2][dim];
                    double nextPos = displayRoute.ps[i + 1][dim];
                    if ( ((prevPos < thisPos) && (nextPos > thisPos)) ||
                         ((prevPos > thisPos) && (nextPos < thisPos)) )
                    {
                        // Determine limits if the s-bend is not due to an
                        // obstacle.  In this case we need to limit the channel
                        // to the span of the adjoining segments to this one.
                        if ((prevPos < thisPos) && (nextPos > thisPos))
                        {
                            minLim = std::max(minLim, prevPos);
                            maxLim = std::min(maxLim, nextPos);
                            isZBend = true;
                        }
                        else // if ((prevPos > thisPos) && (nextPos < thisPos))
                        {
                            minLim = std::max(minLim, nextPos);
                            maxLim = std::min(maxLim, prevPos);
                            isSBend = true;
                        }
                    }
                }

                // Preserve the approach side at directional first/last
                // segments ending at pins (Aksem #145).
                const size_t routeSize = displayRoute.size();
                if ((checkpoints.empty()) && (routeSize >= 4) &&
                        ((i == 2) || (i + 2 == routeSize)))
                {
                    const std::pair<ConnEnd, ConnEnd> ends =
                            (*curr)->endpointConnEnds();
                    if (i == 2)
                    {
                        const Point& pinPoint = displayRoute.ps[0];
                        const Point& bendPoint = displayRoute.ps[1];
                        const ConnEnd *end = connEndAtPoint(ends, pinPoint);
                        if (end && (bendPoint.y == pinPoint.y) &&
                                (dim == XDIM) &&
                                (displayRoute.ps[1].x == displayRoute.ps[2].x))
                        {
                            constrainSegmentNearPin(minLim, maxLim, thisPos,
                                    pinPoint, true, *end);
                        }
                        else if (end && (bendPoint.x == pinPoint.x) &&
                                (dim == YDIM) &&
                                (displayRoute.ps[1].y == displayRoute.ps[2].y))
                        {
                            constrainSegmentNearPin(minLim, maxLim, thisPos,
                                    pinPoint, false, *end);
                        }
                    }
                    if (i + 2 == routeSize)
                    {
                        const Point& pinPoint = displayRoute.ps[routeSize - 1];
                        const Point& bendPoint = displayRoute.ps[routeSize - 2];
                        const ConnEnd *end = connEndAtPoint(ends, pinPoint);
                        if (end && (bendPoint.y == pinPoint.y) &&
                                (dim == XDIM) &&
                                (displayRoute.ps[routeSize - 3].x ==
                                 bendPoint.x))
                        {
                            constrainSegmentNearPin(minLim, maxLim, thisPos,
                                    pinPoint, true, *end);
                        }
                        else if (end && (bendPoint.x == pinPoint.x) &&
                                (dim == YDIM) &&
                                (displayRoute.ps[routeSize - 3].y ==
                                 bendPoint.y))
                        {
                            constrainSegmentNearPin(minLim, maxLim, thisPos,
                                    pinPoint, false, *end);
                        }
                    }
                }

                NudgingShiftSegment *nss = new NudgingShiftSegment(*curr,
                        indexLow, indexHigh, isSBend, isZBend, dim,
                        minLim, maxLim);
                nss->checkpoints = checkpoints;
                segmentList.push_back(nss);
            }
        }
    }
}


typedef std::vector<ConnRef *> ConnRefVector;
typedef std::vector<Polygon> RouteVector;


class CmpLineOrder
{
    public:
        CmpLineOrder(PtOrderMap& ord, const size_t dim)
            : orders(ord),
              dimension(dim)
        {
        }
        bool operator()(const ShiftSegment *lhsSuper,
                const ShiftSegment *rhsSuper,
                bool *comparable = nullptr) const
        {
            const NudgingShiftSegment *lhs =
                    static_cast<const NudgingShiftSegment *> (lhsSuper);
            const NudgingShiftSegment *rhs =
                    static_cast<const NudgingShiftSegment *> (rhsSuper);
            if (comparable)
            {
                *comparable = true;
            }
            Point lhsLow  = lhs->lowPoint();
            Point rhsLow  = rhs->lowPoint();
            size_t altDim = (dimension + 1) % 2;
#ifndef NDEBUG
            const Point& lhsHigh = lhs->highPoint();
            const Point& rhsHigh = rhs->highPoint();
            COLA_ASSERT(lhsLow[dimension] == lhsHigh[dimension]);
            COLA_ASSERT(rhsLow[dimension] == rhsHigh[dimension]);
#endif

            // We consider things at effectively the same position to
            // be ordered based on their order and fixedOrder, so only
            // compare segments further apart than the nudgeDistance.
            if (lhsLow[dimension] != rhsLow[dimension])
            {
                return lhsLow[dimension] < rhsLow[dimension];
            }

            // If one of these is fixed, then determine order based on
            // fixed segment, that is, order so the fixed segment doesn't
            // block movement.
            bool oneIsFixed = false;
            const int lhsFixedOrder = lhs->fixedOrder(oneIsFixed);
            const int rhsFixedOrder = rhs->fixedOrder(oneIsFixed);
            if (oneIsFixed && (lhsFixedOrder != rhsFixedOrder))
            {
                return lhsFixedOrder < rhsFixedOrder;
            }

            // C-bends that did not have a clear order with s-bends might
            // not have a good ordering here, so compare their order in
            // terms of C-bend direction and S-bends and use that if it
            // differs for the two segments.
            const int lhsOrder = lhs->order();
            const int rhsOrder = rhs->order();
            if (lhsOrder != rhsOrder)
            {
                return lhsOrder < rhsOrder;
            }

            // Need to index using the original point into the map, so find it.
            Point& unchanged = (lhsLow[altDim] > rhsLow[altDim]) ?
                    lhsLow : rhsLow;

            PtOrder& lowOrder = orders[unchanged];
            int lhsPos = lowOrder.positionFor(dimension, lhs->connRef);
            int rhsPos = lowOrder.positionFor(dimension, rhs->connRef);
            if ((lhsPos == -1) || (rhsPos == -1))
            {
                // A value for rhsPos or lhsPos mean the points are not directly
                // comparable, meaning they are at the same position but cannot
                // overlap (they are just collinear.  The relative order for
                // these segments is not important since we do not constrain
                // them against each other.
                //COLA_ASSERT(lhs->overlapsWith(rhs, dimension) == false);
                // We do need to be consistent though.
                if (comparable)
                {
                    *comparable = false;
                }
                return lhsLow[altDim] < rhsLow[altDim];
            }
            return lhsPos < rhsPos;
        }

        PtOrderMap& orders;
        const size_t dimension;
};


// We can't use the normal sort algorithm for lists since it is not possible
// to compare all elements, but there will be an ordering defined between
// most of the elements.  Hence we order these, using insertion sort, and
// the case of them not being able to be compared is handled by not setting
// up any constraints between such segments when doing the nudging.
//
static ShiftSegmentList linesort(bool nudgeFinalSegments,
        ShiftSegmentList origList, CmpLineOrder& comparison)
{
    // Cope with end segments that are getting moved and will line up with
    // other segments of the same connector.  We do this by merging them into
    // a single NudgingShiftSegment.
    if (nudgeFinalSegments)
    {
        for (ShiftSegmentList::iterator currSegIt = origList.begin();
                currSegIt != origList.end(); ++currSegIt)
        {
            for (ShiftSegmentList::iterator otherSegIt = currSegIt;
                    otherSegIt != origList.end(); )
            {
                NudgingShiftSegment *currSeg =
                        static_cast<NudgingShiftSegment *> (*currSegIt);
                NudgingShiftSegment *otherSeg =
                        static_cast<NudgingShiftSegment *> (*otherSegIt);
                if ((currSegIt != otherSegIt) && currSeg && otherSeg &&
                        currSeg->shouldAlignWith(otherSeg, comparison.dimension))
                {
                    currSeg->mergeWith(otherSeg, comparison.dimension);
                    delete otherSeg;
                    otherSegIt = origList.erase(otherSegIt);
                }
                else
                {
                    ++otherSegIt;
                }
            }
        }
    }

    ShiftSegmentList resultList;

    size_t origListSize = origList.size();
    size_t deferredN = 0;
    while (!origList.empty())
    {
        // Get and remove the first element from the origList.
        ShiftSegment *segment = origList.front();
        origList.pop_front();

        // Find the insertion point in the resultList.
        bool allComparable = true;
        ShiftSegmentList::iterator curr;
        for (curr = resultList.begin(); curr != resultList.end(); ++curr)
        {
            bool comparable = false;
            bool lessThan = comparison(segment, *curr, &comparable);
            allComparable &= comparable;

            if (comparable && lessThan)
            {
                // If it is comparable and lessThan, then we have found the
                // insertion point.
                break;
            }
        }

        if (resultList.empty() || allComparable || (deferredN >= origListSize))
        {
            // Insert the element into the resultList at the required point.
            resultList.insert(curr, segment);
            // Reset the origListSize and deferred counter.
            deferredN = 0;
            origListSize = origList.size();
        }
        else
        {
            // This wasn't comparable to anything in the sorted list,
            // so defer addition of the segment till later.
            origList.push_back(segment);
            deferredN++;
        }
    }

    return resultList;
}


// Moves segments forward in the sorted list where they have to be placed
// before an earlier segment to keep collinear fixed segments apart (see
// NudgingShiftSegment::orderForCollinearFixedNeighbours()).  Only the moved
// segment changes its place, so the other segments keep their order.
// Overlapping segments of a pair of connectors in keptTogether (none if null)
// are left out: nudgeRegion() gives them one position, so no order keeps their
// fixed segments apart.
// Returns whether any two of the segments have a required order, moved or not.
static bool orderForCollinearFixedSegments(ShiftSegmentList& segments,
        const UnsignedPairSet *keptTogether)
{
    bool orderRequired = false;
    // The requirements of three or more connectors can form a cycle, which
    // would move segments back and forth, so the number of passes is limited.
    for (size_t pass = 0; pass < segments.size(); ++pass)
    {
        bool moved = false;
        for (ShiftSegmentList::iterator curr = segments.begin();
                !moved && (curr != segments.end()); ++curr)
        {
            const NudgingShiftSegment *currSeg =
                    static_cast<const NudgingShiftSegment *> (*curr);
            for (ShiftSegmentList::iterator later = std::next(curr);
                    later != segments.end(); ++later)
            {
                const NudgingShiftSegment *laterSeg =
                        static_cast<const NudgingShiftSegment *> (*later);
                int order = laterSeg->orderForCollinearFixedNeighbours(currSeg);
                if ((order != 0) && keptTogether &&
                        (keptTogether->count(UnsignedPair(
                            laterSeg->connRef->id(),
                            currSeg->connRef->id())) > 0) &&
                        laterSeg->overlapsWith(currSeg, laterSeg->dimension))
                {
                    order = 0;
                }
                orderRequired |= (order != 0);
                if (order < 0)
                {
                    segments.splice(curr, segments, later);
                    moved = true;
                    break;
                }
            }
        }
        if (!moved)
        {
            break;
        }
    }
    return orderRequired;
}


// Moves the first of the segments, and all that have to be nudged together
// with it, from segments to region, which is cleared first.  There must be at
// least one segment in segments.  Two segments are
// nudged together if they overlap or, with joinCollinearFixed, if they have a
// required order (see
// NudgingShiftSegment::orderForCollinearFixedNeighbours()), and so are all
// segments that such pairs connect.
static void takeRegion(ShiftSegmentList& segments, ShiftSegmentList& region,
        const size_t dimension, const bool joinCollinearFixed)
{
    const auto nudgedTogether = [=](const NudgingShiftSegment *segment,
            const NudgingShiftSegment *member)
    {
        // Named with its class, so that it isn't a virtual call: this runs for
        // most pairs of segments, and is slower if it isn't inlined.
        return segment->NudgingShiftSegment::overlapsWith(member, dimension) ||
                (joinCollinearFixed &&
                 (segment->orderForCollinearFixedNeighbours(member) != 0));
    };

    region.clear();
    region.splice(region.end(), segments, segments.begin());
    std::vector<const NudgingShiftSegment *> members(1,
            static_cast<const NudgingShiftSegment *> (region.front()));

    // Most regions have one segment, so counting comparisons starts only when
    // a second one joins.
    ShiftSegmentList::iterator curr = segments.begin();
    while ((curr != segments.end()) && !nudgedTogether(
                static_cast<const NudgingShiftSegment *> (*curr), members[0]))
    {
        ++curr;
    }
    if (curr == segments.end())
    {
        return;
    }
    size_t compared = 1;
    for (ShiftSegmentList::iterator it = segments.begin();
            it != segments.end(); ++it)
    {
        if (it == curr)
        {
            compared = 0;
        }
        static_cast<NudgingShiftSegment *> (*it)->comparedMembers = compared;
    }

    // When a segment joins, those passed before can overlap it, so they are
    // considered again, but compared only with the segments that have joined
    // since: comparing them with the whole region each time is slow for large
    // regions.
    while (curr != segments.end())
    {
        NudgingShiftSegment *segment =
                static_cast<NudgingShiftSegment *> (*curr);
        bool joins = false;
        while (!joins && (segment->comparedMembers < members.size()))
        {
            joins = nudgedTogether(segment,
                    members[segment->comparedMembers++]);
        }
        if (joins)
        {
            members.push_back(segment);
            region.splice(region.end(), segments, curr);
            curr = segments.begin();
        }
        else
        {
            ++curr;
        }
    }
}


// Sets the gap to sepDist in those of gapConstraints that push a segment of
// region beyond its limits (see NudgingShiftSegment::solvedWithinLimits()),
// directly or through other segments.  Reducing the others too would move
// segments closer together that have room.  The variables must hold the
// solution for the current gaps, and sepDist must be smaller than these.
// Returns whether there is any such constraint.
static bool reduceGapsPushingBeyondLimits(const ShiftSegmentList& region,
        const Constraints& gapConstraints, const double sepDist)
{
    std::set<const Variable *> pushed;
    for (ShiftSegmentList::const_iterator curr = region.begin();
            curr != region.end(); ++curr)
    {
        const NudgingShiftSegment *segment =
                static_cast<const NudgingShiftSegment *> (*curr);
        if (!segment->solvedWithinLimits())
        {
            pushed.insert(segment->variable);
        }
    }

    bool reduced = false;
    bool found = !pushed.empty();
    while (found)
    {
        found = false;
        for (Constraints::const_iterator curr = gapConstraints.begin();
                curr != gapConstraints.end(); ++curr)
        {
            Constraint *constraint = *curr;
            // Only a constraint without slack pushes.  One that is already
            // reduced has a gap of sepDist.
            const double slack = constraint->right->finalPosition -
                    constraint->left->finalPosition - constraint->gap;
            if ((constraint->gap > sepDist) && (slack < 0.0001) &&
                    (pushed.count(constraint->left) ||
                     pushed.count(constraint->right)))
            {
                pushed.insert(constraint->left);
                pushed.insert(constraint->right);
                constraint->gap = sepDist;
                found = true;
                reduced = true;
            }
        }
    }
    return reduced;
}


typedef std::list<ShiftSegment *> ShiftSegmentPtrList;

class PotentialSegmentConstraint
{
    public:
        PotentialSegmentConstraint(size_t index1, size_t index2,
                const Variables& vs)
            : index1(index1),
              index2(index2),
              vs(vs)
        {
        }

        bool operator<(const PotentialSegmentConstraint rhs) const
        {
            return sepDistance() < rhs.sepDistance();
        }
        double sepDistance(void) const
        {
            if (!stillValid())
            {
                return 0;
            }
            return fabs(vs[index1]->finalPosition - vs[index2]->finalPosition);
        }
        bool stillValid(void) const
        {
            return (index1 != index2);
        }
        void rewriteIndex(size_t oldIndex, size_t newIndex)
        {
            if (index1 == oldIndex)
            {
                index1 = newIndex;
            }

            if (index2 == oldIndex)
            {
                index2 = newIndex;
            }
        }

        size_t index1;
        size_t index2;

    private:
        const Variables& vs;
};


void recordUnsatisfiedRanges(const Variables& vs,
        std::list<UnsatisfiedRange>& unsatisfiedRanges)
{
    for (size_t i = 0; i < vs.size(); ++i)
    {
        // For each variable...
        if (vs[i]->id != freeSegmentID)
        {
            // If it is a fixed segment (should stay still)...
            if (fabs(vs[i]->finalPosition -
                    vs[i]->desiredPosition) > 0.0001)
            {
                // We record ranges of unsatisfied variables based on
                // the channel edges.
                if (vs[i]->id == channelLeftID)
                {
                    // This is the left-hand-side of a channel.
                    // A channel has a side variable only where it
                    // is bounded (see nudging.h), so a left side
                    // need not be followed by a right side: the
                    // next variable can be the next segment's, or
                    // there is none after the last segment's
                    // channel. When there is a next variable, start a
                    // range over it: it covers the gap constraint to the
                    // next segment, which is what has to shrink when a
                    // lone channel side is moved (Aksem #39). Only a side
                    // last in vs has no next variable and records nothing.
                    if ((unsatisfiedRanges.empty() ||
                            (unsatisfiedRanges.back().first !=
                            unsatisfiedRanges.back().second)) &&
                            (i + 1 < vs.size()))
                    {
                        // There are no existing unsatisfied ranges,
                        // or there are but they are a valid range
                        // (we've encountered the right-hand channel
                        // edges already).
                        // So, start a new unsatisfied range.
                        unsatisfiedRanges.push_back(
                                std::make_pair(i, i + 1));
                    }
                }
                else if (vs[i]->id == channelRightID)
                {
                    // This is the right-hand-side of a channel.
                    if (unsatisfiedRanges.empty())
                    {
                        // There are no existing unsatisfied ranges,
                        // so start a new unsatisfied range.
                        // We are looking at a unsatisfied right side
                        // where the left side was satisfied, so the
                        // range begins at the previous variable,
                        // the channel's left side if it has one.
                        // A channel without a left bound has no left
                        // side variable, so the previous variable is
                        // then this segment's own, and the side
                        // starts no range (see the left side above).
                        // A right side first in vs has no variable
                        // before it, and starts no range either.
                        if ((i > 0) && (vs[i - 1]->id == channelLeftID))
                        {
                            unsatisfiedRanges.push_back(
                                    std::make_pair(i - 1, i));
                        }
                    }
                    else
                    {
                        // Expand the existing range to include index.
                        unsatisfiedRanges.back().second = i;
                    }
                }
                else if (vs[i]->id == fixedSegmentID)
                {
                    // Fixed connector segments can also start and
                    // extend unsatisfied variable ranges.
                    if (unsatisfiedRanges.empty())
                    {
                        // There are no existing unsatisfied ranges,
                        // so start a new unsatisfied range.
                        unsatisfiedRanges.push_back(
                                std::make_pair(i, i));
                    }
                    else
                    {
                        // Expand the existing range to include index.
                        unsatisfiedRanges.back().second = i;
                    }
                }
            }
        }
    }
}


class ImproveOrthogonalRoutes
{
public:
    ImproveOrthogonalRoutes(Router *router);
    void execute(void);

private:
    void simplifyOrthogonalRoutes(void);
    void buildOrthogonalNudgingOrderInfo(void);
    void nudgeOrthogonalRoutes(size_t dimension,
           bool justUnifying = false);
    // Moves the segments of currentRegion.  With justUnifying, aligns free
    // segments where possible, whatever their order.  Otherwise, nudges apart
    // those that overlap, in the order of the list, and centres s- and z-bends
    // in their channels where the others leave room.  With
    // separateCollinearFixed (only without justUnifying), also separates
    // segments that have a required order (see
    // NudgingShiftSegment::orderForCollinearFixedNeighbours()), and keeps
    // every segment within
    // NudgingShiftSegment::limitsKeepingFixedNeighbours().
    // Returns whether a solution was found.  Without one, the segments are
    // left in place.
    bool nudgeRegion(const ShiftSegmentList& currentRegion, size_t dimension,
           bool justUnifying, bool separateCollinearFixed);

    Router *m_router;
    PtOrderMap m_point_orders;
    UnsignedPairSet m_shared_path_connectors_with_common_endpoints;
    ShiftSegmentList m_segment_list;
};


ImproveOrthogonalRoutes::ImproveOrthogonalRoutes(Router *router)
    : m_router(router)
{
}

void ImproveOrthogonalRoutes::execute(void)
{
    TIMER_START(m_router, tmOrthogNudge);

    m_shared_path_connectors_with_common_endpoints.clear();

    // Simplify routes.
    simplifyOrthogonalRoutes();

    // Build a cache that denotes whether a certain segment of a connector
    // contains a checkpoint.  We can't just compare positions, since routes
    // can be moved away from their original positions during nudging.
    buildConnectorRouteCheckpointCache(m_router);

    // Do Unifying first, by itself.  This greedily tries to position free
    // segments in overlapping channels at the same position.  This way they
    // have correct nudging orders determined for them since they will form
    // shared paths, rather than segments just positioned as an results of
    // the routing process.  Of course, don't do this when rerouting with
    // a fixedSharedPathPenalty since these routes include extra segments
    // we want to keep apart which prevent some shared paths.
    if (m_router->routingOption(performUnifyingNudgingPreprocessingStep) &&
            (m_router->routingParameter(fixedSharedPathPenalty) == 0))
    {
        for (size_t dimension = 0; dimension < 2; ++dimension)
        {
            // Just perform Unifying operation.
            bool justUnifying = true;
            m_segment_list.clear();
            buildOrthogonalNudgingSegments(m_router, dimension, m_segment_list);
            buildOrthogonalChannelInfo(m_router, dimension, m_segment_list);
            nudgeOrthogonalRoutes(dimension, justUnifying);
        }
    }

#ifndef DEBUG_JUST_UNIFY
    // Do the Nudging and centring.
    for (size_t dimension = 0; dimension < 2; ++dimension)
    {
        m_point_orders.clear();
        // Build nudging info.
        // XXX Needs to be rebuilt for each dimension, cause of shifting
        //     points.  Maybe we could modify the point orders.
        buildOrthogonalNudgingOrderInfo();

        // Do the centring and nudging.
        m_segment_list.clear();
        buildOrthogonalNudgingSegments(m_router, dimension, m_segment_list);
        buildOrthogonalChannelInfo(m_router, dimension, m_segment_list);
        nudgeOrthogonalRoutes(dimension);
    }
#endif // DEBUG_JUST_UNIFY

    // Resimplify all the display routes that may have been split.
    simplifyOrthogonalRoutes();

    m_router->improveOrthogonalTopology();

    // Clear the segment-checkpoint cache for connectors.
    clearConnectorRouteCheckpointCache(m_router);

    TIMER_STOP(m_router);
}

void ImproveOrthogonalRoutes::nudgeOrthogonalRoutes(size_t dimension,
       bool justUnifying)
{
    bool nudgeFinalSegments = m_router->routingOption(
            nudgeOrthogonalSegmentsConnectedToShapes);

    size_t totalSegmentsToShift = m_segment_list.size();
    size_t numOfSegmentsShifted = 0;

    // Do the actual nudging.
    ShiftSegmentList currentRegion;
    while (!m_segment_list.empty())
    {
        // Progress reporting and continuation check.
        numOfSegmentsShifted = totalSegmentsToShift - m_segment_list.size();
        m_router->performContinuationCheck(
                (dimension == XDIM) ? TransactionPhaseOrthogonalNudgingX :
                TransactionPhaseOrthogonalNudgingY, numOfSegmentsShifted,
                totalSegmentsToShift);

        takeRegion(m_segment_list, currentRegion, dimension, !justUnifying);

        bool separateCollinearFixed = false;
        if (! justUnifying)
        {
            CmpLineOrder lineSortComp(m_point_orders, dimension);
            currentRegion = linesort(nudgeFinalSegments, currentRegion,
                    lineSortComp);
            separateCollinearFixed =
                    orderForCollinearFixedSegments(currentRegion,
                            m_router->routingOption(
                                nudgeSharedPathsWithCommonEndPoint) ?
                            nullptr :
                            &m_shared_path_connectors_with_common_endpoints);
        }

        if (currentRegion.size() == 1)
        {
            // Save creating the solver instance if there is just one
            // immovable segment, or if we are in the unifying stage.
            if (currentRegion.front()->immovable() || justUnifying)
            {
                delete currentRegion.front();
                continue;
            }
        }

        if (!nudgeRegion(currentRegion, dimension, justUnifying,
                    separateCollinearFixed) && separateCollinearFixed)
        {
            // The required order doesn't fit.  An overlap of fixed segments
            // is better than a region that isn't nudged at all, so nudge the
            // segments as if there were no required order: in the regions
            // that overlapping alone gives, so that one that can't be nudged
            // doesn't keep the others in place, and sorted again from the
            // order they were created in, because linesort() depends on the
            // order of its input where segments aren't comparable.  (After
            // the id counter wraps, that can be another order, but still not
            // one that depends on addresses.)
            currentRegion.sort([](const ShiftSegment *lhs,
                        const ShiftSegment *rhs)
                    { return lhs->uniqueId < rhs->uniqueId; });
            ShiftSegmentList part;
            while (!currentRegion.empty())
            {
                takeRegion(currentRegion, part, dimension, false);
                CmpLineOrder lineSortComp(m_point_orders, dimension);
                part = linesort(nudgeFinalSegments, part, lineSortComp);
                if ((part.size() > 1) || !part.front()->immovable())
                {
                    nudgeRegion(part, dimension, justUnifying, false);
                }
                for_each(part.begin(), part.end(), delete_object());
            }
        }
        for_each(currentRegion.begin(), currentRegion.end(), delete_object());
    }
}


bool ImproveOrthogonalRoutes::nudgeRegion(
        const ShiftSegmentList& currentRegion, size_t dimension,
        bool justUnifying, bool separateCollinearFixed)
{
    bool nudgeSharedPathsWithCommonEnd = m_router->routingOption(
            nudgeSharedPathsWithCommonEndPoint);
    double baseSepDist = m_router->routingParameter(idealNudgingDistance);
    COLA_ASSERT(baseSepDist >= 0);

    // Process these segments.
    std::list<size_t> freeIndexes;
    Variables vs;
    Constraints cs;
    Constraints gapcs;
    ShiftSegmentPtrList prevVars;
    double sepDist = baseSepDist;
#ifdef NUDGE_DEBUG
    fprintf(stderr, "-------------------------------------------------------\n");
    fprintf(stderr, "%s -- size: %d\n", (justUnifying) ? "Unifying" : "Nudging",
            (int) currentRegion.size());
#endif
#ifdef NUDGE_DEBUG_SVG
    printf("\n\n");
#endif
    for (ShiftSegmentList::const_iterator currSegmentIt = currentRegion.begin();
            currSegmentIt != currentRegion.end(); ++currSegmentIt )
    {
        NudgingShiftSegment *currSegment = static_cast<NudgingShiftSegment *> (*currSegmentIt);

        // Create a solver variable for the position of this segment.
        currSegment->createSolverVariable(justUnifying);

        vs.push_back(currSegment->variable);
        size_t index = vs.size() - 1;
#ifdef NUDGE_DEBUG
        fprintf(stderr,"line(%d)  %.15f  dim: %d pos: %.16f\n"
               "min: %.16f  max: %.16f\n"
               "minEndPt: %.16f  maxEndPt: %.16f weight: %g cc: %d\n",
                currSegment->connRef->id(),
                currSegment->lowPoint()[dimension], (int) dimension,
                currSegment->variable->desiredPosition,
                currSegment->minSpaceLimit, currSegment->maxSpaceLimit,
                currSegment->lowPoint()[!dimension], currSegment->highPoint()[!dimension],
                currSegment->variable->weight,
                (int) currSegment->checkpoints.size());
#endif
#ifdef NUDGE_DEBUG_SVG
        // Debugging info:
        double minP = std::max(currSegment->minSpaceLimit, -5000.0);
        double maxP = std::min(currSegment->maxSpaceLimit, 5000.0);
        fprintf(stdout, "<rect style=\"fill: #f00; opacity: 0.2;\" "
                "x=\"%g\" y=\"%g\" width=\"%g\" height=\"%g\" />\n",
                currSegment->lowPoint()[XDIM], minP,
                currSegment->highPoint()[XDIM] - currSegment->lowPoint()[XDIM],
                maxP - minP);
        fprintf(stdout, "<line style=\"stroke: #000;\" x1=\"%g\" "
                "y1=\"%g\" x2=\"%g\" y2=\"%g\" />\n",
                currSegment->lowPoint()[XDIM], currSegment->lowPoint()[YDIM],
                currSegment->highPoint()[XDIM], currSegment->highPoint()[YDIM]);
#endif

        if (justUnifying)
        {
            // Just doing centring, not nudging.
            // Record the index of the variable so we can use it as
            // a segment to potentially constrain to other segments.
            if (currSegment->variable->weight == freeWeight)
            {
                freeIndexes.push_back(index);
            }
            // Thus, we don't need to constrain position against other
            // segments.
            prevVars.push_back(&(*currSegment));
            continue;
        }

        // The constraints generated here must be in order of
        // leftBoundary-segment ... segment-segment ... segment-rightBoundary
        // since this order is leveraged later for rewriting the
        // separations of unsatisfable channel groups.

        double minLimit = currSegment->minSpaceLimit;
        double maxLimit = currSegment->maxSpaceLimit;
        if (separateCollinearFixed)
        {
            // The required order can push any segment of the region, not only
            // those that need it.  The limits aren't stored in the segment:
            // if the order doesn't fit, the region is nudged without it, and
            // an s- or z-bend is then centred in its whole channel.
            currSegment->limitsKeepingFixedNeighbours(minLimit, maxLimit);
        }

        // Constrain to channel boundary.
        if (!currSegment->fixed)
        {
            // If this segment has a limit to its left, then constrain
            // its placement as such.
            if (minLimit > -CHANNEL_MAX)
            {
                vs.push_back(new Variable(channelLeftID,
                            minLimit, fixedWeight));
                cs.push_back(new Constraint(vs[vs.size() - 1], vs[index],
                            0.0));
            }
        }

        // Constrain position in relation to previously seen segments,
        // if necessary (i.e. when they could overlap or have a required
        // order).
        for (ShiftSegmentPtrList::iterator prevVarIt = prevVars.begin();
                prevVarIt != prevVars.end(); ++prevVarIt)
        {
            NudgingShiftSegment *prevSeg =
                    static_cast<NudgingShiftSegment *> (*prevVarIt);
            Variable *prevVar = prevSeg->variable;

            const bool overlaps =
                    currSegment->overlapsWith(prevSeg, dimension);
            const bool orderOnly = !overlaps && separateCollinearFixed &&
                    (currSegment->orderForCollinearFixedNeighbours(
                         prevSeg) != 0);
            if ((overlaps || orderOnly) &&
                    (!(currSegment->fixed) || !(prevSeg->fixed)))
            {
                // If there is a previous segment to the left that
                // could overlap this in the shift direction, then
                // constrain the two segments to be separated.
                // Though don't add the constraint if both the
                // segments are fixed in place.
                double thisSepDist = sepDist;
                bool equality = false;
                if (currSegment->shouldAlignWith(prevSeg, dimension))
                {
                    // Handles the case where the two end segments can
                    // be brought together to make a single segment. This
                    // can help in situations where having the small kink
                    // can restrict other kinds of nudging.
                    thisSepDist = 0;
                    equality = true;
                }
                else if (currSegment->canAlignWith(prevSeg, dimension))
                {
                    // We need to address the problem of two neighbouring
                    // segments of the same connector being kept separated
                    // due only to a kink created in the other dimension.
                    // Here, we let such segments drift back together.
                    thisSepDist = 0;
                }
                else if (!nudgeSharedPathsWithCommonEnd && !orderOnly &&
                        (m_shared_path_connectors_with_common_endpoints.count(
                             UnsignedPair(currSegment->connRef->id(), prevSeg->connRef->id())) > 0))
                {
                    // We don't want to nudge apart these two segments
                    // since they are from a shared path with a common
                    // endpoint.  There might be multiple chains of
                    // segments that don't all have the same endpoints
                    // so we need to make this an equality to prevent
                    // some of them possibly getting nudged apart.
                    thisSepDist = 0;
                    equality = true;
                }

                Constraint *constraint = new Constraint(prevVar,
                        vs[index], thisSepDist, equality);
                cs.push_back(constraint);
                if (thisSepDist)
                {
                    // Add to the list of gap constraints so we can
                    // rewrite the separation distance later.
                    gapcs.push_back(constraint);
                }
            }
        }

        if (!currSegment->fixed)
        {
            // If this segment has a limit to its right, then constrain
            // its placement as such.
            if (maxLimit < CHANNEL_MAX)
            {
                vs.push_back(new Variable(channelRightID,
                            maxLimit, fixedWeight));
                cs.push_back(new Constraint(vs[index], vs[vs.size() - 1],
                            0.0));
            }
        }

        prevVars.push_back(&(*currSegment));
    }

    std::list<PotentialSegmentConstraint> potentialConstraints;
    if (justUnifying)
    {
        for (std::list<size_t>::iterator curr = freeIndexes.begin();
                curr != freeIndexes.end(); ++curr)
        {
            for (std::list<size_t>::iterator curr2 = curr;
                    curr2 != freeIndexes.end(); ++curr2)
            {
                if (curr == curr2)
                {
                    continue;
                }
                potentialConstraints.push_back(
                        PotentialSegmentConstraint(*curr, *curr2, vs));
            }
        }
    }
#ifdef NUDGE_DEBUG
    for (unsigned i = 0;i < vs.size(); ++i)
    {
        fprintf(stderr, "-vs[%d]=%f\n", i, vs[i]->desiredPosition);
    }
#endif
    // Repeatedly try solving this.  There are two cases:
    //  -  When Unifying, we greedily place as many free segments as
    //     possible at the same positions, that way they have more
    //     accurate nudging orders determined for them in the Nudging
    //     stage.
    //  -  When Nudging, if we can't fit all the segments with the
    //     default nudging distance we try smaller separation
    //     distances till we find a solution that is satisfied.
    bool justAddedConstraint = false;
    bool satisfied;

    std::list<UnsatisfiedRange> unsatisfiedRanges;
    do
    {
        IncSolver f(vs, cs);
        f.solve();

        // Record the ranges of variables whose constraints the
        // solution doesn't satisfy.  When unifying, a constraint just
        // added is rolled back; when nudging, the separations within the
        // ranges are reduced and the problem is solved again.
        //
        // A moved side whose channel has no other side records a range
        // over the gap to the next variable (see nudging.h), so that gap
        // shrinks rather than the solution being accepted while a
        // crowded channel keeps its full separation and stacks the
        // segments onto one line (Aksem #39, #64).  A moved side that
        // starts no range at all - a right side first in the variables,
        // or a lone left side last - records nothing and its movement
        // alone does not keep the problem unsatisfied.
        recordUnsatisfiedRanges(vs, unsatisfiedRanges);

        // Determine if the problem was satisfied.
        satisfied = unsatisfiedRanges.empty();
        if (satisfied && separateCollinearFixed)
        {
            // The solution can still move a channel side that starts no
            // range.  updatePositionsFromSolver() would put a segment back
            // within its channel, which could break the required order, but
            // not within the narrower limits, so a connector could leave its
            // end point in the wrong direction.
            for (ShiftSegmentList::const_iterator curr = currentRegion.begin();
                    satisfied && (curr != currentRegion.end()); ++curr)
            {
                satisfied = static_cast<const NudgingShiftSegment *> (*curr)->
                        solvedWithinLimits();
            }
        }

#ifdef NUDGE_DEBUG
        if (!satisfied)
        {
            fprintf(stderr,"unsatisfied\n");
        }
#endif

        if (justUnifying)
        {
            // When we're centring, we'd like to greedily place as many
            // segments as possible at the same positions, that way they
            // have more accurate nudging orders determined for them.
            //
            // We do this by taking pairs of adjoining free segments and
            // attempting to constrain them to have the same position,
            // starting from the closest up to the furthest.

            if (justAddedConstraint)
            {
                COLA_ASSERT(potentialConstraints.size() > 0);
                if (!satisfied)
                {
                    // We couldn't satisfy the problem with the added
                    // potential constraint, so we can't position these
                    // segments together.  Roll back.
                    potentialConstraints.pop_front();
                    delete cs.back();
                    cs.pop_back();
                }
                else
                {
                    // We could position these two segments together.
                    PotentialSegmentConstraint& pc =
                            potentialConstraints.front();

                    // Rewrite the indexes of these two variables to
                    // one, so we need not worry about redundant
                    // equality constraints.
                    for (std::list<PotentialSegmentConstraint>::iterator
                            it = potentialConstraints.begin();
                            it != potentialConstraints.end(); ++it)
                    {
                        it->rewriteIndex(pc.index1, pc.index2);
                    }
                    potentialConstraints.pop_front();
                }
            }
            potentialConstraints.sort();
            justAddedConstraint = false;

            // Remove now invalid potential segment constraints.
            // This could have been caused by the variable rewriting.
            while (!potentialConstraints.empty() &&
                   !potentialConstraints.front().stillValid())
            {
                potentialConstraints.pop_front();
            }

            if (!potentialConstraints.empty())
            {
                // We still have more possibilities to consider.
                // Create a constraint for this, add it, and mark as
                // unsatisfied, so the problem gets re-solved.
                PotentialSegmentConstraint& pc =
                        potentialConstraints.front();
                COLA_ASSERT(pc.index1 != pc.index2);
                cs.push_back(new Constraint(vs[pc.index1], vs[pc.index2],
                        0, true));
                satisfied = false;
                justAddedConstraint = true;
            }
        }
        else
        {
            if (!satisfied)
            {
                // Reduce the separation distance.
                sepDist -= (baseSepDist / nudgeReductionSteps);
#ifndef NDEBUG
                for (std::list<UnsatisfiedRange>::iterator it =
                        unsatisfiedRanges.begin();
                        it != unsatisfiedRanges.end(); ++it)
                {
                    // A range starts at a channel side or at a fixed
                    // segment.  It ends at a channel side or a fixed
                    // segment, or else at the variable after a lone left
                    // side, which is the next segment's own variable and
                    // so can be a free segment (Aksem #39, #64).
                    COLA_ASSERT((vs[it->first]->id == channelLeftID) ||
                            (vs[it->first]->id == fixedSegmentID));
                }
#endif
#ifdef NUDGE_DEBUG
                for (std::list<UnsatisfiedRange>::iterator it =
                        unsatisfiedRanges.begin();
                        it != unsatisfiedRanges.end(); ++it)
                {
                    fprintf(stderr, "unsatisfiedVarRange(%ld, %ld)\n",
                            it->first, it->second);
                }
                fprintf(stderr, "unsatisfied, trying %g\n", sepDist);
#endif
                // And rewrite all the gap constraints to have the new
                // reduced separation distance.
                bool gapsReduced = false;
                bool withinUnsatisfiedGroup = false;
                for (Constraints::iterator cIt = cs.begin();
                        !unsatisfiedRanges.empty() && (cIt != cs.end()); ++cIt)
                {
                    UnsatisfiedRange& range = unsatisfiedRanges.front();
                    Constraint *constraint = *cIt;

                    if (constraint->left == vs[range.first])
                    {
                        // Entered an unsatisfied range of variables.
                        withinUnsatisfiedGroup = true;
                    }

                    if (withinUnsatisfiedGroup && (constraint->gap > 0))
                    {
                        // Rewrite constraints in unsatisfied ranges
                        // that have a non-zero gap.
                        constraint->gap = sepDist;
                        gapsReduced = true;
                    }

                    if (constraint->right == vs[range.second])
                    {
                        // Left an unsatisfied range of variables.
                        withinUnsatisfiedGroup = false;
                        unsatisfiedRanges.pop_front();
                        if (unsatisfiedRanges.empty())
                        {
                            // And there are no more unsatisfied variables.
                            break;
                        }
                    }
                }
                // A range can end at a variable that no constraint has on
                // its right, so the loop above may not reach a constraint
                // that removes it.  Ranges are recomputed after the next
                // solve, so don't keep a stale range and refuse every
                // later solution (Aksem #121).
                unsatisfiedRanges.clear();

                if (separateCollinearFixed && !gapsReduced)
                {
                    // No range says which separations to reduce: a segment is
                    // beyond its limits without one, or the constraints in
                    // the range have no gap.
                    gapsReduced = reduceGapsPushingBeyondLimits(currentRegion,
                            gapcs, sepDist);
                }
                if (separateCollinearFixed && !gapsReduced)
                {
                    // Solving again would give the same result, so reduce all.
                    for (Constraints::iterator cIt = gapcs.begin();
                            cIt != gapcs.end(); ++cIt)
                    {
                        (*cIt)->gap = sepDist;
                    }
                }
            }
        }
    }
    while (!satisfied && (sepDist > 0.0001));

    if (satisfied)
    {
#ifdef NUDGE_DEBUG
        fprintf(stderr,"satisfied at nudgeDist = %g\n", sepDist);
#endif
        for (ShiftSegmentList::const_iterator currSegment = currentRegion.begin();
                currSegment != currentRegion.end(); ++currSegment)
        {
            NudgingShiftSegment *segment =
                    static_cast<NudgingShiftSegment *> (*currSegment);

            segment->updatePositionsFromSolver(justUnifying);
        }
    }
#ifdef NUDGE_DEBUG
    for(unsigned i=0;i<vs.size();i++) {
        fprintf(stderr, "+vs[%d]=%f\n",i,vs[i]->finalPosition);
    }
#endif
#ifdef NUDGE_DEBUG_SVG
    for (ShiftSegmentList::const_iterator currSegment = currentRegion.begin();
            currSegment != currentRegion.end(); ++currSegment)
    {
        NudgingShiftSegment *segment =
                static_cast<NudgingShiftSegment *> (*currSegment);

        fprintf(stdout, "<line style=\"stroke: #00F;\" x1=\"%g\" "
                "y1=\"%g\" x2=\"%g\" y2=\"%g\" />\n",
                segment->lowPoint()[XDIM], segment->variable->finalPosition,
                segment->highPoint()[XDIM], segment->variable->finalPosition);
    }
#endif
    for_each(vs.begin(), vs.end(), delete_object());
    for_each(cs.begin(), cs.end(), delete_object());
    return satisfied;
}


void ImproveOrthogonalRoutes::simplifyOrthogonalRoutes(void)
{
    // Simplify routes.
    for (ConnRefList::const_iterator curr = m_router->connRefs.begin();
            curr != m_router->connRefs.end(); ++curr)
    {
        if ((*curr)->routingType() != ConnType_Orthogonal)
        {
            continue;
        }
        (*curr)->set_route((*curr)->displayRoute().simplify());
    }
}


// True when two route bounding boxes have at least a point in common.  Two
// orthogonal routes can only cross or share a path where their boxes overlap,
// so disjoint boxes mean the pair needs no geometric work at all.
bool boxesOverlap(const Box &a, const Box &b)
{
    return (a.min.x <= b.max.x) && (b.min.x <= a.max.x) &&
           (a.min.y <= b.max.y) && (b.min.y <= a.max.y);
}


// Populates m_point_orders and m_shared_path_connectors_with_common_endpoints.
void ImproveOrthogonalRoutes::buildOrthogonalNudgingOrderInfo(void)
{
    // Simplify routes.
    simplifyOrthogonalRoutes();

    bool buildSharedPathInfo = false;
    if (!m_router->routingOption(Avoid::nudgeSharedPathsWithCommonEndPoint) &&
            m_shared_path_connectors_with_common_endpoints.empty())
    {
        // We're not going to nudge apart shared paths with common ends so we
        // will need to store information about this during the crossing
        // detection.
        buildSharedPathInfo = true;
    }


    // Make a vector of the ConnRefList, for convenience.
    ConnRefVector connRefs(m_router->connRefs.begin(), m_router->connRefs.end());

    // Make a temporary copy of all the connector displayRoutes.
    RouteVector connRoutes(connRefs.size());
    for (size_t ind = 0; ind < connRefs.size(); ++ind)
    {
        connRoutes[ind] = connRefs[ind]->displayRoute();
    }

    // Bounding box of each route, so that the two loops below can skip
    // connector pairs whose routes cannot possibly interact.  Splitting adds
    // points that lie on existing segments, so the boxes stay valid for the
    // crossing loop as well.  Without this the cost of building the nudging
    // order info is quadratic in the number of connectors even when the routes
    // are far apart (issue #39).  This holds exactly for horizontal and
    // vertical segments; a pair of routes that only has diagonal segments
    // (fixed routes, or the direct line of a connector that no path reaches)
    // may be skipped here, which also avoids a false midVertexNumber()
    // assertion on such pairs (Aksem #73).
    std::vector<Box> connBounds(connRefs.size());
    for (size_t ind = 0; ind < connRefs.size(); ++ind)
    {
        connBounds[ind] = connRoutes[ind].offsetBoundingBox(0.0);
    }

    // Both loops below only consider pairs of routes that can interact, and
    // enumerating every pair to reject it with a bounding box test is still
    // quadratic in the number of connectors.  Bucket the orthogonal routes by
    // their x extent instead and query just the buckets a route covers.  The
    // candidates are sorted by connector index afterwards, so the pairs are
    // processed in exactly the order the all-pairs loops used.
    std::vector<size_t> orthoConns;
    orthoConns.reserve(connRefs.size());
    for (size_t ind = 0; ind < connRefs.size(); ++ind)
    {
        if (connRefs[ind]->routingType() == ConnType_Orthogonal)
        {
            orthoConns.push_back(ind);
        }
    }

    double lowestX = 0.0;
    double highestX = 0.0;
    for (size_t i = 0; i < orthoConns.size(); ++i)
    {
        const Box &box = connBounds[orthoConns[i]];
        if (i == 0)
        {
            lowestX = box.min.x;
            highestX = box.max.x;
        }
        else
        {
            lowestX = std::min(lowestX, (double)box.min.x);
            highestX = std::max(highestX, (double)box.max.x);
        }
    }

    const size_t routeBucketCount = std::max<size_t>(1,
            2 * (size_t)std::sqrt((double)std::max<size_t>(orthoConns.size(), 1)));
    const double routeBucketWidth = (routeBucketCount > 1) ?
            (highestX - lowestX) / (double)routeBucketCount : 0.0;

    const auto routeBucketOf = [&](const double value) -> size_t
    {
        if (routeBucketWidth <= 0.0)
        {
            return 0;
        }
        const size_t bucket = (size_t)((value - lowestX) / routeBucketWidth);
        return std::min(bucket, routeBucketCount - 1);
    };

    std::vector<std::vector<size_t> > routeBuckets(routeBucketCount);
    for (size_t i = 0; i < orthoConns.size(); ++i)
    {
        const size_t ind = orthoConns[i];
        const size_t first = routeBucketOf(connBounds[ind].min.x);
        const size_t last = routeBucketOf(connBounds[ind].max.x);
        for (size_t b = first; b <= last; ++b)
        {
            routeBuckets[b].push_back(ind);
        }
    }

    std::vector<unsigned int> candidateStamp(connRefs.size(), 0);
    unsigned int stamp = 0;
    std::vector<size_t> candidates;
    const auto gatherCandidates = [&](const size_t ind)
    {
        candidates.clear();
        ++stamp;
        const size_t first = routeBucketOf(connBounds[ind].min.x);
        const size_t last = routeBucketOf(connBounds[ind].max.x);
        for (size_t b = first; b <= last; ++b)
        {
            for (size_t c = 0; c < routeBuckets[b].size(); ++c)
            {
                const size_t candidate = routeBuckets[b][c];
                if ((candidate == ind) || (candidateStamp[candidate] == stamp))
                {
                    continue;
                }
                candidateStamp[candidate] = stamp;
                candidates.push_back(candidate);
            }
        }
        std::sort(candidates.begin(), candidates.end());
    };

    // Do segment splitting.
    for (size_t ind1 = 0; ind1 < connRefs.size(); ++ind1)
    {
        ConnRef *conn = connRefs[ind1];
        if (conn->routingType() != ConnType_Orthogonal)
        {
            continue;
        }

        gatherCandidates(ind1);
        for (size_t c = 0; c < candidates.size(); ++c)
        {
            const size_t ind2 = candidates[c];

            if (!boxesOverlap(connBounds[ind1], connBounds[ind2]))
            {
                // The routes cannot share a point, so route2 has nothing to
                // split at.
                continue;
            }

            Avoid::Polygon& route = connRoutes[ind1];
            Avoid::Polygon& route2 = connRoutes[ind2];
            splitBranchingSegments(route2, true, route);
        }
    }

    for (size_t ind1 = 0; ind1 < connRefs.size(); ++ind1)
    {
        ConnRef *conn = connRefs[ind1];
        if (conn->routingType() != ConnType_Orthogonal)
        {
            continue;
        }

        gatherCandidates(ind1);
        for (size_t c = 0; c < candidates.size(); ++c)
        {
            const size_t ind2 = candidates[c];
            if (ind2 <= ind1)
            {
                continue;
            }

            if (!boxesOverlap(connBounds[ind1], connBounds[ind2]))
            {
                // No crossing and no shared path is possible between routes
                // whose bounding boxes do not even touch.
                continue;
            }

            ConnRef *conn2 = connRefs[ind2];
            Avoid::Polygon& route = connRoutes[ind1];
            Avoid::Polygon& route2 = connRoutes[ind2];
            unsigned int crossingFlags = 0;
            ConnectorCrossings cross(route2, true, route, conn2, conn);
            cross.pointOrders = &m_point_orders;
            for (size_t i = 1; i < route.size(); ++i)
            {
                const bool finalSegment = ((i + 1) == route.size());
                cross.countForSegment(i, finalSegment);

                crossingFlags |= cross.crossingFlags;
            }
            if (buildSharedPathInfo &&
                    (crossingFlags & CROSSING_SHARES_PATH_AT_END))
            {
                // Record if these two connectors have a shared path with a
                // common end point.
                m_shared_path_connectors_with_common_endpoints.insert(
                        UnsignedPair(conn->id(), conn2->id()));
            }
        }
    }
}


extern void improveOrthogonalRoutes(Router *router)
{
    ImproveOrthogonalRoutes improver(router);
    improver.execute();
}


}
