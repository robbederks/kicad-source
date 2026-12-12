/*
 * This program source code file is part of KiCad, a free EDA CAD application.
 *
 * Copyright The KiCad Developers, see AUTHORS.txt for contributors.
 *
 * This program is free software; you can redistribute it and/or
 * modify it under the terms of the GNU General Public License
 * as published by the Free Software Foundation; either version 2
 * of the License, or (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program; if not, you may find one here:
 * http://www.gnu.org/licenses/old-licenses/gpl-2.0.html
 * or you may search the http://www.gnu.org website for the version 2 license,
 * or you may write to the Free Software Foundation, Inc.,
 * 51 Franklin Street, Fifth Floor, Boston, MA  02110-1301, USA
 */

#include <qa_utils/wx_utils/unit_test_utils.h>

#include <cmath>
#include <random>

#include <geometry/shape_poly_set.h>


namespace
{
const int MM = 1000000;
const int MAX_ERROR = 5000;


SHAPE_POLY_SET box( int aLeft, int aTop, int aRight, int aBottom )
{
    SHAPE_POLY_SET poly;

    poly.NewOutline();
    poly.Append( aLeft, aTop );
    poly.Append( aRight, aTop );
    poly.Append( aRight, aBottom );
    poly.Append( aLeft, aBottom );
    return poly;
}


/// A polygon with \a aCorners corners around a centre, turned by \a aAngle
SHAPE_POLY_SET ring( int aX, int aY, int aRadiusX, int aRadiusY, int aCorners, double aAngle )
{
    SHAPE_POLY_SET poly;

    poly.NewOutline();

    for( int ii = 0; ii < aCorners; ++ii )
    {
        double at = 2 * M_PI * ii / aCorners;
        double x = aRadiusX * std::cos( at );
        double y = aRadiusY * std::sin( at );

        poly.Append( aX + KiROUND( x * std::cos( aAngle ) - y * std::sin( aAngle ) ),
                     aY + KiROUND( x * std::sin( aAngle ) + y * std::cos( aAngle ) ) );
    }

    return poly;
}


/// Copper with holes in it the way clearances leave them: round ones, long ones and ones
/// with a few corners, some of them over each other and some close to each other
SHAPE_POLY_SET copper( std::mt19937& aRng, int aHoles )
{
    std::uniform_int_distribution<int>     at( 0, 20 * MM );
    std::uniform_int_distribution<int>     radius( MM / 5, 2 * MM );
    std::uniform_int_distribution<int>     corners( 3, 40 );
    std::uniform_real_distribution<double> angle( 0, M_PI );

    SHAPE_POLY_SET poly = box( 0, 0, 20 * MM, 20 * MM );
    SHAPE_POLY_SET holes;

    for( int ii = 0; ii < aHoles; ++ii )
        holes.Append( ring( at( aRng ), at( aRng ), radius( aRng ), radius( aRng ), corners( aRng ),
                            angle( aRng ) ) );

    poly.BooleanSubtract( holes );
    return poly;
}


double perimeter( const SHAPE_POLY_SET& aPoly )
{
    double length = 0;

    for( auto it = aPoly.CIterateSegmentsWithHoles(); it; ++it )
        length += ( *it ).Length();

    return length;
}


/// @return the area of what \a aPoly has that \a aOther doesn't come within \a aTolerance of
double areaBeyond( const SHAPE_POLY_SET& aPoly, const SHAPE_POLY_SET& aOther, int aTolerance )
{
    SHAPE_POLY_SET rest = aPoly;
    SHAPE_POLY_SET other = aOther;

    other.Inflate( aTolerance, CORNER_STRATEGY::ROUND_ALL_CORNERS, std::max( aTolerance / 10, 1 ) );
    rest.BooleanSubtract( other );
    return rest.Area();
}


/// Offsets a copy of \a aPoly each way and has the two come out as the same shape.
///
/// The corners are worked out from the same edges, and land on the same or the next
/// coordinate.  What is left of a hole when it is about to close can be there in one and not
/// in the other for that, so the two are compared with a tolerance that closes those, and
/// that is far smaller than anything that is there in only one of them by mistake.
void checkOffset( const SHAPE_POLY_SET& aPoly, int aAmount, CORNER_STRATEGY aStrategy,
                  int aMaxError = MAX_ERROR, int aTolerance = 30 )
{
    SHAPE_POLY_SET standard = aPoly;
    SHAPE_POLY_SET direct = aPoly;

    standard.Inflate( aAmount, aStrategy, aMaxError, false, false );
    direct.Inflate( aAmount, aStrategy, aMaxError, false, true );

    BOOST_CHECK_EQUAL( areaBeyond( direct, standard, aTolerance ), 0 );
    BOOST_CHECK_EQUAL( areaBeyond( standard, direct, aTolerance ), 0 );
    BOOST_CHECK_EQUAL( direct.OutlineCount() > 0, standard.OutlineCount() > 0 );
    BOOST_CHECK_LE( direct.FullPointCount(), standard.FullPointCount() + standard.FullPointCount() / 50 + 4 );
}
} // namespace


BOOST_AUTO_TEST_SUITE( InflateDirectJoins )


BOOST_AUTO_TEST_CASE( SquareHole )
{
    SHAPE_POLY_SET poly = box( 0, 0, 10 * MM, 10 * MM );

    poly.BooleanSubtract( box( 4 * MM, 4 * MM, 6 * MM, 6 * MM ) );

    // The hole keeps its four corners, where the union finds the same four points
    SHAPE_POLY_SET direct = poly;

    direct.Inflate( MM / 2, CORNER_STRATEGY::ROUND_ALL_CORNERS, MAX_ERROR, false, true );

    BOOST_REQUIRE_EQUAL( direct.OutlineCount(), 1 );
    BOOST_REQUIRE_EQUAL( direct.HoleCount( 0 ), 1 );
    BOOST_CHECK_EQUAL( direct.CHole( 0, 0 ).PointCount(), 4 );
    BOOST_CHECK_EQUAL( direct.CHole( 0, 0 ).BBox().GetWidth(), MM );

    checkOffset( poly, MM / 2, CORNER_STRATEGY::ROUND_ALL_CORNERS );

    // Too far for the hole to be there still
    checkOffset( poly, 2 * MM, CORNER_STRATEGY::ROUND_ALL_CORNERS );
}


BOOST_AUTO_TEST_CASE( ChamfersComeBackTogether )
{
    // What a fill does for its minimum width: every corner of a hole is cut off by the
    // deflating, and what is left of that cut is gone once it is inflated again
    std::mt19937 rng( 20261212 );

    for( int ii = 0; ii < 60; ++ii )
    {
        BOOST_TEST_CONTEXT( "Case " << ii )
        {
            SHAPE_POLY_SET poly = copper( rng, 5 + ii );
            int            amount = MM / 10 + ( ii % 5 ) * MM / 20;

            poly.Deflate( amount, CORNER_STRATEGY::CHAMFER_ALL_CORNERS, MAX_ERROR );
            checkOffset( poly, amount, CORNER_STRATEGY::ROUND_ALL_CORNERS );

            poly.Fracture();
            checkOffset( poly, amount, CORNER_STRATEGY::ROUND_ALL_CORNERS );
        }
    }
}


BOOST_AUTO_TEST_CASE( EitherWay )
{
    std::mt19937 rng( 42 );

    for( int ii = 0; ii < 60; ++ii )
    {
        BOOST_TEST_CONTEXT( "Case " << ii )
        {
            SHAPE_POLY_SET poly = copper( rng, 5 + ii );
            int            amount = MM / 20 + ( ii % 7 ) * MM / 10;

            checkOffset( poly, amount, CORNER_STRATEGY::ROUND_ALL_CORNERS );
            checkOffset( poly, amount, CORNER_STRATEGY::CHAMFER_ALL_CORNERS );
            checkOffset( poly, -amount, CORNER_STRATEGY::ROUND_ALL_CORNERS );
            checkOffset( poly, -amount, CORNER_STRATEGY::CHAMFER_ALL_CORNERS );
        }
    }
}


BOOST_AUTO_TEST_CASE( SmallCoordinates )
{
    // Edges of a few units, where a join is rounded by about as much as it moves
    std::mt19937                       rng( 7 );
    std::uniform_int_distribution<int> at( 0, 400 );
    std::uniform_int_distribution<int> radius( 5, 60 );
    std::uniform_int_distribution<int> corners( 3, 12 );

    for( int ii = 0; ii < 200; ++ii )
    {
        BOOST_TEST_CONTEXT( "Case " << ii )
        {
            SHAPE_POLY_SET poly = box( 0, 0, 400, 400 );
            SHAPE_POLY_SET holes;

            for( int jj = 0; jj < 3 + ii % 20; ++jj )
                holes.Append( ring( at( rng ), at( rng ), radius( rng ), radius( rng ), corners( rng ), 0.3 * jj ) );

            poly.BooleanSubtract( holes );

            checkOffset( poly, 3 + ii % 9, CORNER_STRATEGY::ROUND_ALL_CORNERS, 1, 3 );
        }
    }
}


BOOST_AUTO_TEST_SUITE_END()
