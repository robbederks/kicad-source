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
#include <settings/settings_manager.h>
#include <optional>

#include <pcbnew/board.h>
#include <pcbnew/pad.h>
#include <pcbnew/pcb_track.h>
#include <pcbnew/pcbexpr_evaluator.h>

#include <geometry/shape_circle.h>
#include <geometry/shape_arc.h>
#include <geometry/eda_angle.h>
#include <router/pns_component_dragger.h>
#include <router/pns_dragger.h>
#include <router/pns_routing_settings.h>
#include <router/pns_arc.h>
#include <router/pns_line.h>
#include <router/pns_line_placer.h>
#include <router/pns_multi_dragger.h>
#include <router/pns_item.h>
#include <router/pns_kicad_iface.h>
#include <router/pns_node.h>
#include <router/pns_router.h>
#include <router/pns_segment.h>
#include <router/pns_shove.h>
#include <router/pns_sizes_settings.h>
#include <router/pns_solid.h>
#include <router/pns_topology.h>
#include <router/pns_via.h>

static bool isCopper( const PNS::ITEM* aItem )
{
    if( !aItem )
        return false;

    BOARD_ITEM* parent = aItem->Parent();

    if( parent && parent->Type() == PCB_PAD_T )
    {
        PAD* pad = static_cast<PAD*>( parent );

        if( pad->IsAperturePad() || pad->IsNPTHWithNoCopper() )
            return false;
    }

    return true;
}


static bool isHole( const PNS::ITEM* aItem )
{
    if( !aItem )
        return false;

    return aItem->OfKind( PNS::ITEM::HOLE_T );
}


static bool isEdge( const PNS::ITEM* aItem )
{
    if( !aItem )
        return false;

    const BOARD_ITEM *parent = aItem->BoardItem();

    return parent && ( parent->IsOnLayer( Edge_Cuts ) || parent->IsOnLayer( Margin ) );
}


class MOCK_RULE_RESOLVER : public PNS::RULE_RESOLVER
{
public:
    MOCK_RULE_RESOLVER() : m_clearanceEpsilon( 10 )
    {
    }

    virtual ~MOCK_RULE_RESOLVER() {}

    virtual int Clearance( const PNS::ITEM* aA, const PNS::ITEM* aB,
                           bool aUseClearanceEpsilon = true ) override
    {
        PNS::CONSTRAINT constraint;
        int             rv = 0;
        PNS_LAYER_RANGE     layers;

        if( !aB )
            layers = aA->Layers();
        else if( isEdge( aA ) )
            layers = aB->Layers();
        else if( isEdge( aB ) )
            layers = aA->Layers();
        else
            layers = aA->Layers().Intersection( aB->Layers() );

        // Normalize layer range (no -1 magic numbers)
        layers = layers.Intersection( PNS_LAYER_RANGE( PCBNEW_LAYER_ID_START, PCB_LAYER_ID_COUNT - 1 ) );

        // electrical clearances are net-aware; physical clearances are net-blind; same-net or
        // free-pad pairs with no positive physical rule fall back to -1.
        const bool sameNet = aA && aB && aA->Net() && aA->Net() == aB->Net();
        const bool freePad = aA && aB && ( aA->IsFreePad() || aB->IsFreePad() );

        for( int layer = layers.Start(); layer <= layers.End(); ++layer )
        {
            if( !sameNet && !freePad )
            {
                if( isHole( aA ) && isHole( aB ) )
                {
                    if( QueryConstraint( PNS::CONSTRAINT_TYPE::CT_HOLE_TO_HOLE, aA, aB, layer, &constraint ) )
                    {
                        if( constraint.m_Value.Min() > rv )
                            rv = constraint.m_Value.Min();
                    }
                }
                else if( isHole( aA ) || isHole( aB ) )
                {
                    if( QueryConstraint( PNS::CONSTRAINT_TYPE::CT_HOLE_CLEARANCE, aA, aB, layer, &constraint ) )
                    {
                        if( constraint.m_Value.Min() > rv )
                            rv = constraint.m_Value.Min();
                    }
                }
                else if( isCopper( aA ) && ( !aB || isCopper( aB ) ) )
                {
                    if( QueryConstraint( PNS::CONSTRAINT_TYPE::CT_CLEARANCE, aA, aB, layer, &constraint ) )
                    {
                        if( constraint.m_Value.Min() > rv )
                            rv = constraint.m_Value.Min();
                    }
                }
                else if( isEdge( aA ) || ( aB && isEdge( aB ) ) )
                {
                    if( QueryConstraint( PNS::CONSTRAINT_TYPE::CT_EDGE_CLEARANCE, aA, aB, layer, &constraint ) )
                    {
                        if( constraint.m_Value.Min() > rv )
                            rv = constraint.m_Value.Min();
                    }
                }
            }

            if( isHole( aA ) || isHole( aB ) )
            {
                if( QueryConstraint( PNS::CONSTRAINT_TYPE::CT_PHYSICAL_HOLE_CLEARANCE, aA, aB, layer, &constraint ) )
                {
                    if( constraint.m_Value.Min() > rv )
                        rv = constraint.m_Value.Min();
                }
            }

            if( QueryConstraint( PNS::CONSTRAINT_TYPE::CT_PHYSICAL_CLEARANCE, aA, aB, layer, &constraint ) )
            {
                if( constraint.m_Value.Min() > rv )
                    rv = constraint.m_Value.Min();
            }
        }

        if( ( sameNet || freePad ) && rv == 0 )
            rv = -1;

        return rv;
    }

    bool HasUserDefinedPhysicalConstraint() override { return m_hasUserPhysicalRules; }

    virtual PNS::NET_HANDLE DpCoupledNet( PNS::NET_HANDLE aNet ) override
    {
        auto it = m_dpCoupledNets.find( aNet );
        return it == m_dpCoupledNets.end() ? nullptr : it->second;
    }

    virtual int DpNetPolarity( PNS::NET_HANDLE aNet ) override { return -1; }

    virtual bool DpNetPair( const PNS::ITEM* aItem, PNS::NET_HANDLE& aNetP,
                            PNS::NET_HANDLE& aNetN ) override
    {
        return false;
    }

    virtual int NetCode( PNS::NET_HANDLE aNet ) override
    {
        return -1;
    }

    virtual wxString NetName( PNS::NET_HANDLE aNet ) override
    {
        return wxEmptyString;
    }

    virtual bool QueryConstraint( PNS::CONSTRAINT_TYPE aType, const PNS::ITEM* aItemA,
                                  const PNS::ITEM* aItemB, int aLayer,
                                  PNS::CONSTRAINT* aConstraint ) override
    {
        ITEM_KEY key;

        key.a = aItemA;
        key.b = aItemB;
        key.type = aType;

        auto it = m_ruleMap.find( key );

        if( it == m_ruleMap.end() )
        {
            int cl;
            switch( aType )
            {
            case PNS::CONSTRAINT_TYPE::CT_CLEARANCE:      cl = m_defaultClearance;   break;
            case PNS::CONSTRAINT_TYPE::CT_HOLE_TO_HOLE:   cl = m_defaultHole2Hole;   break;
            case PNS::CONSTRAINT_TYPE::CT_HOLE_CLEARANCE: cl = m_defaultHole2Copper; break;
            case PNS::CONSTRAINT_TYPE::CT_PHYSICAL_CLEARANCE:
                if( m_defaultPhysicalClearance == 0 )
                    return false;
                cl = m_defaultPhysicalClearance;
                break;
            case PNS::CONSTRAINT_TYPE::CT_PHYSICAL_HOLE_CLEARANCE:
                if( m_defaultPhysicalHoleClearance == 0 )
                    return false;
                cl = m_defaultPhysicalHoleClearance;
                break;
            default: return false;
            }

            //printf("GetDef %s %s %d cl %d\n", aItemA->KindStr().c_str(), aItemB->KindStr().c_str(), aType, cl );

            aConstraint->m_Type = aType;
            aConstraint->m_Value.SetMin( cl );

            return true;
        }
        else
        {
            *aConstraint = it->second;
        }

        return true;
    }

    int ClearanceEpsilon() const override { return m_clearanceEpsilon; }

    struct ITEM_KEY
    {
        const PNS::ITEM*     a = nullptr;
        const PNS::ITEM*     b = nullptr;
        PNS::CONSTRAINT_TYPE type;

        bool operator==( const ITEM_KEY& other ) const
        {
            return a == other.a && b == other.b && type == other.type;
        }

        bool operator<( const ITEM_KEY& other ) const
        {
            if( a < other.a )
            {
                return true;
            }
            else if ( a == other.a )
            {
                if( b < other.b )
                    return true;
                else if ( b == other.b )
                    return type < other.type;
            }

            return false;
        }
    };

    bool IsInNetTie( const PNS::ITEM* aA ) override { return false; }

    bool IsNetTieExclusion( const PNS::ITEM* aItem, const VECTOR2I& aCollisionPos,
                            const PNS::ITEM* aCollidingItem ) override
    {
        return false;
    }

    bool IsDrilledHole( const PNS::ITEM* aItem ) override { return false; }

    bool IsNonPlatedSlot( const PNS::ITEM* aItem ) override { return false; }

    bool IsKeepout( const PNS::ITEM* aObstacle, const PNS::ITEM* aItem, bool* aEnforce ) override
    {
        return false;
    }

    void AddMockRule( PNS::CONSTRAINT_TYPE aType, const PNS::ITEM* aItemA, const PNS::ITEM* aItemB,
                      PNS::CONSTRAINT& aConstraint )
    {
        ITEM_KEY key;

        key.a = aItemA;
        key.b = aItemB;
        key.type = aType;

        m_ruleMap[key] = aConstraint;
    }

    int  m_defaultClearance = 200000;
    std::map<PNS::NET_HANDLE, PNS::NET_HANDLE> m_dpCoupledNets;
    int  m_defaultHole2Hole = 220000;
    int  m_defaultHole2Copper = 210000;
    int  m_defaultPhysicalClearance = 0;     // 0 means "rule does not match this pair"
    int  m_defaultPhysicalHoleClearance = 0; // 0 means "rule does not match this pair"
    bool m_hasUserPhysicalRules = false;

private:
    std::map<ITEM_KEY, PNS::CONSTRAINT> m_ruleMap;
    int                                 m_clearanceEpsilon;
};

struct PNS_TEST_FIXTURE;

class MOCK_PNS_KICAD_IFACE : public PNS_KICAD_IFACE_BASE
{
public:
    MOCK_PNS_KICAD_IFACE( PNS_TEST_FIXTURE *aFixture ) :
        m_testFixture( aFixture )
    {}

    ~MOCK_PNS_KICAD_IFACE() override {}

    void HideItem( PNS::ITEM* aItem ) override {};
    void DisplayItem( const PNS::ITEM* aItem, int aClearance, bool aEdit = false,
                      int aFlags = 0 ) override {};
    PNS::RULE_RESOLVER* GetRuleResolver() override;

    bool TestInheritTrackWidth( PNS::ITEM* aItem, int* aInheritedWidth,
                                const VECTOR2I& aStartPosition = VECTOR2I() )
    {
        m_startLayer = aItem->Layer();
        return inheritTrackWidth( aItem, aInheritedWidth, aStartPosition );
    }

private:
    PNS_TEST_FIXTURE* m_testFixture;
};


struct PNS_TEST_FIXTURE
{
    PNS_TEST_FIXTURE()
    {
        m_router = new PNS::ROUTER;
        m_iface = new MOCK_PNS_KICAD_IFACE( this );
        m_router->SetInterface( m_iface );
    }

    SETTINGS_MANAGER      m_settingsManager;
    PNS::ROUTER*          m_router;
    MOCK_RULE_RESOLVER    m_ruleResolver;
    MOCK_PNS_KICAD_IFACE* m_iface;
    //std::unique_ptr<BOARD> m_board;
};


PNS::RULE_RESOLVER* MOCK_PNS_KICAD_IFACE::GetRuleResolver()
{
    return &m_testFixture->m_ruleResolver;
}

static void dumpObstacles( const PNS::NODE::OBSTACLES &obstacles )
{
    for( const PNS::OBSTACLE& obs : obstacles )
    {
        BOOST_TEST_MESSAGE( wxString::Format( "%p [%s] - %p [%s], clearance %d",
                obs.m_head, obs.m_head->KindStr().c_str(),
                obs.m_item, obs.m_item->KindStr().c_str(),
                obs.m_clearance ) );
    }
}

BOOST_FIXTURE_TEST_CASE( PNSHoleCollisions, PNS_TEST_FIXTURE )
{
    PNS::VIA* v1 = new PNS::VIA( VECTOR2I( 0, 1000000 ), PNS_LAYER_RANGE( F_Cu, B_Cu ), 50000, 10000 );
    PNS::VIA* v2 = new PNS::VIA( VECTOR2I( 0, 2000000 ), PNS_LAYER_RANGE( F_Cu, B_Cu ), 50000, 10000 );

    std::unique_ptr<PNS::NODE> world ( new PNS::NODE );

    v1->SetNet( (PNS::NET_HANDLE) 1 );
    v2->SetNet( (PNS::NET_HANDLE) 2 );

    world->SetMaxClearance( 10000000 );
    world->SetRuleResolver( &m_ruleResolver );

    world->AddRaw( v1 );
    world->AddRaw( v2 );

    BOOST_TEST_MESSAGE( "via to via, no violations" );
    {
        PNS::NODE::OBSTACLES obstacles;
        int count = world->QueryColliding( v1, obstacles );
        dumpObstacles( obstacles );
        BOOST_CHECK_EQUAL( obstacles.size(), 0 );
        BOOST_CHECK_EQUAL( count, 0 );
    }

    BOOST_TEST_MESSAGE( "via to via, forced copper to copper violation" );
    {
        PNS::NODE::OBSTACLES obstacles;
        m_ruleResolver.m_defaultClearance = 1000000;
        world->QueryColliding( v1, obstacles );
        dumpObstacles( obstacles );

        BOOST_CHECK_EQUAL( obstacles.size(), 1 );
        const auto& first = *obstacles.begin();

        BOOST_CHECK_EQUAL( first.m_head, v1 );
        BOOST_CHECK_EQUAL( first.m_item, v2 );
        BOOST_CHECK_EQUAL( first.m_clearance, m_ruleResolver.m_defaultClearance );
    }

    BOOST_TEST_MESSAGE( "via to via, forced hole to hole violation" );
    {
        PNS::NODE::OBSTACLES obstacles;
        m_ruleResolver.m_defaultClearance = 200000;
        m_ruleResolver.m_defaultHole2Hole = 1000000;

        world->QueryColliding( v1, obstacles );
        dumpObstacles( obstacles );

        BOOST_CHECK_EQUAL( obstacles.size(), 1 );
        auto iter = obstacles.begin();
        const auto& first = *iter++;

        BOOST_CHECK_EQUAL( first.m_head, v1->Hole() );
        BOOST_CHECK_EQUAL( first.m_item, v2->Hole() );
        BOOST_CHECK_EQUAL( first.m_clearance, m_ruleResolver.m_defaultHole2Hole );
    }

    BOOST_TEST_MESSAGE( "via to via, forced copper to hole violation" );
    {
        PNS::NODE::OBSTACLES obstacles;
        m_ruleResolver.m_defaultHole2Hole = 220000;
        m_ruleResolver.m_defaultHole2Copper = 1000000;

        world->QueryColliding( v1, obstacles );
        dumpObstacles( obstacles );

        BOOST_CHECK_EQUAL( obstacles.size(), 2 );
        auto iter = obstacles.begin();
        const auto& first = *iter++;

        // There is no guarantee on what order the two collisions will be in...
        BOOST_CHECK( ( first.m_head == v1 && first.m_item == v2->Hole() )
                  || ( first.m_head == v1->Hole() && first.m_item == v2 ) );

        BOOST_CHECK_EQUAL( first.m_clearance, m_ruleResolver.m_defaultHole2Copper );
    }
}


BOOST_FIXTURE_TEST_CASE( PNSViaBackdrillRetention, PNS_TEST_FIXTURE )
{
    PNS::VIA via( VECTOR2I( 1000, 2000 ), PNS_LAYER_RANGE( F_Cu, B_Cu ), 40000, 20000, nullptr,
                  VIATYPE::THROUGH );
    via.SetHoleLayers( PNS_LAYER_RANGE( F_Cu, In2_Cu ) );
    via.SetHolePostMachining( std::optional<PAD_DRILL_POST_MACHINING_MODE>( PAD_DRILL_POST_MACHINING_MODE::COUNTERSINK ) );
    via.SetSecondaryDrill( std::optional<int>( 12000 ) );
    via.SetSecondaryHoleLayers( std::optional<PNS_LAYER_RANGE>( PNS_LAYER_RANGE( F_Cu, In1_Cu ) ) );
    via.SetSecondaryHolePostMachining( std::optional<PAD_DRILL_POST_MACHINING_MODE>( PAD_DRILL_POST_MACHINING_MODE::NOT_POST_MACHINED ) );

    PNS::VIA viaCopy( via );
    std::unique_ptr<PNS::VIA> viaClone( via.Clone() );

    auto checkVia = [&]( const PNS::VIA& candidate )
    {
        BOOST_CHECK_EQUAL( candidate.HoleLayers().Start(), via.HoleLayers().Start() );
        BOOST_CHECK_EQUAL( candidate.HoleLayers().End(), via.HoleLayers().End() );
        BOOST_CHECK( candidate.HolePostMachining().has_value() );
        BOOST_CHECK( candidate.HolePostMachining().value() == PAD_DRILL_POST_MACHINING_MODE::COUNTERSINK );
        BOOST_CHECK( candidate.SecondaryDrill().has_value() );
        BOOST_CHECK_EQUAL( candidate.SecondaryDrill().value(), via.SecondaryDrill().value() );
        BOOST_CHECK( candidate.SecondaryHoleLayers().has_value() );
        BOOST_CHECK_EQUAL( candidate.SecondaryHoleLayers()->Start(),
                           via.SecondaryHoleLayers()->Start() );
        BOOST_CHECK_EQUAL( candidate.SecondaryHoleLayers()->End(),
                           via.SecondaryHoleLayers()->End() );
        BOOST_CHECK( candidate.SecondaryHolePostMachining().has_value() );

        // run this BOOST_CHECK only if possible to avoid crash
        if( candidate.SecondaryHolePostMachining().has_value() )
            BOOST_CHECK( candidate.SecondaryHolePostMachining().value() == via.SecondaryHolePostMachining().value() );
    };

    checkVia( viaCopy );
    checkVia( *viaClone );
}


BOOST_AUTO_TEST_CASE( PCBViaBackdrillCloneRetainsData )
{
    BOARD board;
    PCB_VIA via( &board );

    via.SetPrimaryDrillStartLayer( F_Cu );
    via.SetPrimaryDrillEndLayer( B_Cu );
    via.SetFrontPostMachining( std::optional<PAD_DRILL_POST_MACHINING_MODE>( PAD_DRILL_POST_MACHINING_MODE::COUNTERSINK ) );
    via.SetSecondaryDrillSize( std::optional<int>( 15000 ) );
    via.SetSecondaryDrillStartLayer( F_Cu );
    via.SetSecondaryDrillEndLayer( In2_Cu );

    via.SetBackPostMachining( std::optional<PAD_DRILL_POST_MACHINING_MODE>( PAD_DRILL_POST_MACHINING_MODE::COUNTERBORE ) );
    via.SetTertiaryDrillSize( std::optional<int>( 8000 ) );
    via.SetTertiaryDrillStartLayer( B_Cu );
    via.SetTertiaryDrillEndLayer( In4_Cu );

    PCB_VIA viaCopy( via );
    std::unique_ptr<PCB_VIA> viaClone( static_cast<PCB_VIA*>( via.Clone() ) );

    auto checkVia = [&]( const PCB_VIA& candidate )
    {
        BOOST_CHECK_EQUAL( candidate.GetPrimaryDrillStartLayer(), via.GetPrimaryDrillStartLayer() );
        BOOST_CHECK_EQUAL( candidate.GetPrimaryDrillEndLayer(), via.GetPrimaryDrillEndLayer() );
        BOOST_CHECK( candidate.GetFrontPostMachining().has_value() );
        BOOST_CHECK_EQUAL( static_cast<int>( candidate.GetFrontPostMachining().value() ),
                           static_cast<int>( via.GetFrontPostMachining().value() ) );
        BOOST_CHECK( candidate.GetSecondaryDrillSize().has_value() );
        BOOST_CHECK_EQUAL( candidate.GetSecondaryDrillSize().value(),
                           via.GetSecondaryDrillSize().value() );
        BOOST_CHECK_EQUAL( candidate.GetSecondaryDrillStartLayer(),
                           via.GetSecondaryDrillStartLayer() );
        BOOST_CHECK_EQUAL( candidate.GetSecondaryDrillEndLayer(),
                           via.GetSecondaryDrillEndLayer() );

        BOOST_CHECK( candidate.GetBackPostMachining().has_value() );
        BOOST_CHECK_EQUAL( static_cast<int>( candidate.GetBackPostMachining().value() ),
                           static_cast<int>( via.GetBackPostMachining().value() ) );
        BOOST_CHECK( candidate.GetTertiaryDrillSize().has_value() );
        BOOST_CHECK_EQUAL( candidate.GetTertiaryDrillSize().value(),
                           via.GetTertiaryDrillSize().value() );
        BOOST_CHECK_EQUAL( candidate.GetTertiaryDrillStartLayer(),
                           via.GetTertiaryDrillStartLayer() );
        BOOST_CHECK_EQUAL( candidate.GetTertiaryDrillEndLayer(),
                           via.GetTertiaryDrillEndLayer() );
    };

    checkVia( viaCopy );
    checkVia( *viaClone );
}


/**
 * Test that PNS_LAYER_RANGE(1, 0) is swapped to (0, 1).
 *
 * This is a minimal regression test for https://gitlab.com/kicad/code/kicad/-/issues/20355
 * The actual fix is in pns_kicad_iface.cpp syncPad() which skips creating an
 * INNER_LAYERS SOLID on 2-layer boards. This test verifies the layer range behavior
 * that motivated the fix.
 */
BOOST_AUTO_TEST_CASE( PNSLayerRangeSwapBehavior )
{
    // On a 2-layer board with FRONT_INNER_BACK mode, BoardCopperLayerCount() returns 2.
    // The code would calculate PNS_LAYER_RANGE(1, 2 - 2) = PNS_LAYER_RANGE(1, 0)
    // Since start > end, the constructor swaps them to (0, 1), which would span
    // both F_Cu and B_Cu incorrectly.

    PNS_LAYER_RANGE innerLayersRange2Layer( 1, 0 );  // What would happen on 2-layer board

    // Verify the swap behavior that causes the bug
    BOOST_CHECK_EQUAL( innerLayersRange2Layer.Start(), 0 );
    BOOST_CHECK_EQUAL( innerLayersRange2Layer.End(), 1 );
    BOOST_CHECK( innerLayersRange2Layer.Overlaps( 0 ) );  // F_Cu
    BOOST_CHECK( innerLayersRange2Layer.Overlaps( 1 ) );  // B_Cu

    // On a 4-layer board, inner layers are 1 and 2, so PNS_LAYER_RANGE(1, 4-2) = (1, 2)
    PNS_LAYER_RANGE innerLayersRange4Layer( 1, 2 );  // Correct for 4-layer board

    BOOST_CHECK_EQUAL( innerLayersRange4Layer.Start(), 1 );
    BOOST_CHECK_EQUAL( innerLayersRange4Layer.End(), 2 );
    BOOST_CHECK( !innerLayersRange4Layer.Overlaps( 0 ) ); // F_Cu - should not overlap
    BOOST_CHECK( innerLayersRange4Layer.Overlaps( 1 ) );  // In1_Cu
    BOOST_CHECK( innerLayersRange4Layer.Overlaps( 2 ) );  // In2_Cu
    BOOST_CHECK( !innerLayersRange4Layer.Overlaps( 3 ) ); // B_Cu - should not overlap
}


/**
 * Test that splitting a locked PNS segment preserves the locked marker on both halves.
 *
 * Regression test for https://gitlab.com/kicad/code/kicad/-/issues/21564
 * When a locked track is split by a new route connecting to its middle, both resulting
 * segments must retain the locked state.
 */
BOOST_FIXTURE_TEST_CASE( PNSSegmentSplitPreservesLockedState, PNS_TEST_FIXTURE )
{
    std::unique_ptr<PNS::NODE> world( new PNS::NODE );
    world->SetMaxClearance( 10000000 );
    world->SetRuleResolver( &m_ruleResolver );

    PNS::NET_HANDLE net = (PNS::NET_HANDLE) 1;

    VECTOR2I segStart( 0, 0 );
    VECTOR2I segEnd( 10000000, 0 );
    VECTOR2I splitPt( 5000000, 0 );

    PNS::SEGMENT* lockedSeg = new PNS::SEGMENT( SEG( segStart, segEnd ), net );
    lockedSeg->SetWidth( 250000 );
    lockedSeg->SetLayers( PNS_LAYER_RANGE( F_Cu ) );
    lockedSeg->Mark( PNS::MK_LOCKED );

    BOOST_CHECK( lockedSeg->IsLocked() );

    world->AddRaw( lockedSeg );

    // Clone the locked segment and set up two halves (simulating SplitAdjacentSegments)
    std::unique_ptr<PNS::SEGMENT> clone1( PNS::Clone( *lockedSeg ) );
    std::unique_ptr<PNS::SEGMENT> clone2( PNS::Clone( *lockedSeg ) );

    clone1->SetEnds( segStart, splitPt );
    clone2->SetEnds( splitPt, segEnd );

    BOOST_CHECK_MESSAGE( clone1->IsLocked(),
                         "First half of split locked segment must retain locked state" );
    BOOST_CHECK_MESSAGE( clone2->IsLocked(),
                         "Second half of split locked segment must retain locked state" );
    BOOST_CHECK_EQUAL( clone1->Width(), lockedSeg->Width() );
    BOOST_CHECK_EQUAL( clone2->Width(), lockedSeg->Width() );
}


/**
 * Test that inheritTrackWidth selects the correct track based on cursor proximity.
 *
 * Regression test for https://gitlab.com/kicad/code/kicad/-/issues/19123
 * When a pad has multiple tracks of different widths, the router should inherit
 * the width of the track closest to the cursor, not just the minimum width.
 */
BOOST_FIXTURE_TEST_CASE( PNSInheritTrackWidthCursorProximity, PNS_TEST_FIXTURE )
{
    std::unique_ptr<PNS::NODE> world( new PNS::NODE );
    world->SetMaxClearance( 10000000 );
    world->SetRuleResolver( &m_ruleResolver );

    VECTOR2I padPos( 0, 0 );
    PNS::NET_HANDLE net = (PNS::NET_HANDLE) 1;

    // Pad at origin with a small circular shape
    PNS::SOLID* pad = new PNS::SOLID;
    pad->SetShape( new SHAPE_CIRCLE( padPos, 500000 ) );
    pad->SetPos( padPos );
    pad->SetLayers( PNS_LAYER_RANGE( F_Cu ) );
    pad->SetNet( net );
    world->AddRaw( pad );

    // Narrow track going right (250um width)
    int narrowWidth = 250000;
    PNS::SEGMENT* narrowSeg = new PNS::SEGMENT( SEG( padPos, VECTOR2I( 5000000, 0 ) ), net );
    narrowSeg->SetWidth( narrowWidth );
    narrowSeg->SetLayers( PNS_LAYER_RANGE( F_Cu ) );
    world->AddRaw( narrowSeg );

    // Wide track going up (500um width)
    int wideWidth = 500000;
    PNS::SEGMENT* wideSeg = new PNS::SEGMENT( SEG( padPos, VECTOR2I( 0, -5000000 ) ), net );
    wideSeg->SetWidth( wideWidth );
    wideSeg->SetLayers( PNS_LAYER_RANGE( F_Cu ) );
    world->AddRaw( wideSeg );

    int inherited = 0;

    // Without cursor position, should fall back to minimum width
    BOOST_CHECK( m_iface->TestInheritTrackWidth( pad, &inherited ) );
    BOOST_CHECK_EQUAL( inherited, narrowWidth );

    // Cursor near the narrow track (to the right) should select narrow width
    inherited = 0;
    BOOST_CHECK( m_iface->TestInheritTrackWidth( pad, &inherited, VECTOR2I( 2000000, 0 ) ) );
    BOOST_CHECK_EQUAL( inherited, narrowWidth );

    // Cursor near the wide track (upward) should select wide width
    inherited = 0;
    BOOST_CHECK( m_iface->TestInheritTrackWidth( pad, &inherited, VECTOR2I( 0, -2000000 ) ) );
    BOOST_CHECK_EQUAL( inherited, wideWidth );

    // Cursor slightly offset toward narrow track should still select narrow
    inherited = 0;
    BOOST_CHECK( m_iface->TestInheritTrackWidth( pad, &inherited, VECTOR2I( 100000, 50000 ) ) );
    BOOST_CHECK_EQUAL( inherited, narrowWidth );

    // Cursor slightly offset toward wide track should select wide
    inherited = 0;
    BOOST_CHECK( m_iface->TestInheritTrackWidth( pad, &inherited, VECTOR2I( 50000, -100000 ) ) );
    BOOST_CHECK_EQUAL( inherited, wideWidth );
}


/**
 * Test that PCBEXPR_UCODE correctly identifies geometry-dependent functions during compilation.
 *
 * Regression test for PNS track drag performance. The geometry-dependent flag controls whether
 * segment-by-segment DRC evaluation is performed during routing. When no geometry-dependent
 * functions exist in clearance rules, the expensive per-segment evaluation is skipped.
 */
BOOST_AUTO_TEST_CASE( PCBExprGeometryDependentFunctionDetection )
{
    PCBEXPR_COMPILER compiler( new PCBEXPR_UNIT_RESOLVER() );

    auto compileAndCheck = [&]( const wxString& aExpr, bool aExpectGeometry )
    {
        PCBEXPR_UCODE   ucode;
        PCBEXPR_CONTEXT ctx( 0, F_Cu );

        bool ok = compiler.Compile( aExpr.ToUTF8().data(), &ucode, &ctx );
        BOOST_CHECK_MESSAGE( ok, "Failed to compile: " + aExpr );

        if( ok )
        {
            BOOST_CHECK_MESSAGE( ucode.HasGeometryDependentFunctions() == aExpectGeometry,
                                 wxString::Format( "Expression '%s': expected geometry=%s, got %s",
                                                   aExpr,
                                                   aExpectGeometry ? "true" : "false",
                                                   ucode.HasGeometryDependentFunctions()
                                                           ? "true" : "false" ) );
        }
    };

    // Property-based conditions should NOT be geometry-dependent
    compileAndCheck( wxT( "A.NetClass == 'Power'" ), false );
    compileAndCheck( wxT( "A.Type == 'via'" ), false );
    compileAndCheck( wxT( "A.NetName == '/VCC'" ), false );

    // Geometry-dependent functions SHOULD be detected
    compileAndCheck( wxT( "A.intersectsCourtyard('U1')" ), true );
    compileAndCheck( wxT( "A.intersectsArea('Zone1')" ), true );
    compileAndCheck( wxT( "A.enclosedByArea('Zone1')" ), true );
    compileAndCheck( wxT( "A.intersectsFrontCourtyard('U1')" ), true );
    compileAndCheck( wxT( "A.intersectsBackCourtyard('U1')" ), true );

    // Deprecated aliases should also be detected
    compileAndCheck( wxT( "A.insideCourtyard('U1')" ), true );
    compileAndCheck( wxT( "A.insideArea('Zone1')" ), true );
}


/**
 * Test that collideSimple handles items with null shapes gracefully.
 *
 * Regression test for https://gitlab.com/kicad/code/kicad/-/issues/23851
 * When ITEM::Shape() returns nullptr, collision checking must not crash.
 * The syncPad fix prevents null-shape SOLIDs from entering the PNS world,
 * but collideSimple should also be defensive.
 */
BOOST_FIXTURE_TEST_CASE( PNSCollideSimpleNullShapeGuard, PNS_TEST_FIXTURE )
{
    std::unique_ptr<PNS::NODE> world( new PNS::NODE );
    world->SetMaxClearance( 10000000 );
    world->SetRuleResolver( &m_ruleResolver );

    PNS::NET_HANDLE net1 = (PNS::NET_HANDLE) 1;
    PNS::NET_HANDLE net2 = (PNS::NET_HANDLE) 2;

    PNS::SOLID* solid1 = new PNS::SOLID;
    solid1->SetShape( new SHAPE_CIRCLE( VECTOR2I( 0, 0 ), 500000 ) );
    solid1->SetPos( VECTOR2I( 0, 0 ) );
    solid1->SetLayers( PNS_LAYER_RANGE( F_Cu ) );
    solid1->SetNet( net1 );

    PNS::SOLID* solid2 = new PNS::SOLID;
    solid2->SetShape( new SHAPE_CIRCLE( VECTOR2I( 100000, 0 ), 500000 ) );
    solid2->SetPos( VECTOR2I( 100000, 0 ) );
    solid2->SetLayers( PNS_LAYER_RANGE( F_Cu ) );
    solid2->SetNet( net2 );

    world->AddRaw( solid1 );
    world->AddRaw( solid2 );

    // Verify collision works normally with valid shapes
    PNS::NODE::OBSTACLES obstacles;
    int count = world->QueryColliding( solid1, obstacles );
    BOOST_CHECK( count > 0 );

    // Exercise the null-shape guard in collideSimple by calling Collide() directly with a
    // null-shape solid as the head item. This bypasses the spatial index (which requires a
    // valid shape for bounding-box computation) and hits the exact code path the guard protects.
    PNS::SOLID nullShapeSolid;
    nullShapeSolid.SetPos( VECTOR2I( 0, 0 ) );
    nullShapeSolid.SetLayers( PNS_LAYER_RANGE( F_Cu ) );
    nullShapeSolid.SetNet( net2 );

    bool collided = solid1->Collide( &nullShapeSolid, world.get(), F_Cu, nullptr );
    BOOST_CHECK( !collided );
}


/**
 * Test that COMPONENT_DRAGGER works correctly with basic solid dragging.
 *
 * Regression test for https://gitlab.com/kicad/code/kicad/-/issues/23851
 * Exercises the component dragger Start() and multiple Drag() calls to ensure
 * no crashes occur during the drag sequence. This simulates the core PNS
 * operations that happen during an InlineDrag (G key) of a footprint.
 */
BOOST_FIXTURE_TEST_CASE( PNSComponentDraggerBasicDrag, PNS_TEST_FIXTURE )
{
    std::unique_ptr<PNS::NODE> world( new PNS::NODE );
    world->SetMaxClearance( 10000000 );
    world->SetRuleResolver( &m_ruleResolver );

    PNS::NET_HANDLE net1 = (PNS::NET_HANDLE) 1;

    VECTOR2I pad1Pos( 0, 0 );

    PNS::SOLID* pad1 = new PNS::SOLID;
    pad1->SetShape( new SHAPE_CIRCLE( pad1Pos, 500000 ) );
    pad1->SetPos( pad1Pos );
    pad1->SetLayers( PNS_LAYER_RANGE( F_Cu ) );
    pad1->SetNet( net1 );
    pad1->SetRoutable( true );

    VECTOR2I traceEnd( 2500000, 2500000 );
    PNS::SEGMENT* trace = new PNS::SEGMENT( SEG( pad1Pos, traceEnd ), net1 );
    trace->SetWidth( 250000 );
    trace->SetLayers( PNS_LAYER_RANGE( F_Cu ) );

    world->AddRaw( pad1 );
    world->AddRaw( trace );

    PNS::COMPONENT_DRAGGER dragger( m_router );
    dragger.SetWorld( world.get() );

    PNS::ITEM_SET itemsToDrag;
    itemsToDrag.Add( pad1 );

    bool started = dragger.Start( pad1Pos, itemsToDrag );
    BOOST_REQUIRE( started );

    // Simulate multiple drag events (mimics mouse movement during drag)
    VECTOR2I dragPositions[] = {
        VECTOR2I( 100000, 100000 ),
        VECTOR2I( 500000, 500000 ),
        VECTOR2I( 1000000, 1000000 ),
        VECTOR2I( 500000, 200000 ),
        VECTOR2I( 0, 0 )
    };

    for( const VECTOR2I& pos : dragPositions )
    {
        bool dragOk = dragger.Drag( pos );
        BOOST_CHECK( dragOk );

        PNS::NODE* currentNode = dragger.CurrentNode();
        BOOST_CHECK( currentNode != nullptr );
    }

    // Verify the dragged items set is populated
    PNS::ITEM_SET traces = dragger.Traces();
    BOOST_CHECK( traces.Size() > 0 );

    // Clean up branch nodes before the world is destroyed
    world->KillChildren();
}


// Dragging the apex of an isolated arc outward keeps a single arc in the chain and
// changes its radius. Exercises the LINE::DragArc geometric core added for in-router
// arc dragging.
BOOST_AUTO_TEST_CASE( PNSLineDragArcResize )
{
    // 90-degree CCW arc, centre at origin, radius 1mm.
    SHAPE_ARC arc( VECTOR2I( 0, 0 ), VECTOR2I( 1000000, 0 ), EDA_ANGLE( 90, DEGREES_T ), 250000 );

    SHAPE_LINE_CHAIN chain;
    chain.SetWidth( 250000 );
    chain.Append( arc );

    PNS::LINE line;
    line.SetWidth( 250000 );
    line.Line() = chain;

    BOOST_REQUIRE_EQUAL( line.CLine().ArcCount(), 1 );

    double oldRadius = line.CLine().CArcs()[0].GetRadius();
    int    apexIdx = line.CLine().PointCount() / 2;

    // Pull the apex toward the tangent corner at (1mm, 1mm) to grow the radius.
    line.DragArc( VECTOR2I( 950000, 950000 ), apexIdx );

    BOOST_CHECK_EQUAL( line.CLine().ArcCount(), 1 );
    BOOST_CHECK( line.CLine().PointCount() >= 2 );
    BOOST_CHECK( line.CLine().CArcs()[0].GetRadius() != oldRadius );
}


// Driving the arc endpoints together collapses the arc out of the chain (the
// "collapse to nothing drops it from the route" path in LINE::DragArc).
BOOST_AUTO_TEST_CASE( PNSLineDragArcCollapse )
{
    SHAPE_ARC arc( VECTOR2I( 0, 0 ), VECTOR2I( 1000000, 0 ), EDA_ANGLE( 90, DEGREES_T ), 250000 );

    SHAPE_LINE_CHAIN chain;
    chain.SetWidth( 250000 );
    chain.Append( arc );

    PNS::LINE line;
    line.SetWidth( 250000 );
    line.Line() = chain;

    BOOST_REQUIRE_EQUAL( line.CLine().ArcCount(), 1 );

    // Drag almost onto the tangent corner at (1mm, 1mm), shrinking the arc until its
    // endpoints fall within the keep-track threshold and the arc is dropped. Staying a
    // hair off the corner keeps the constructed radius positive.
    line.DragArc( VECTOR2I( 999950, 999950 ), line.CLine().PointCount() / 2 );

    BOOST_CHECK_EQUAL( line.CLine().ArcCount(), 0 );
}


// An arc whose central angle reaches 180 degrees cannot be dragged, and the refusal
// is reported through the router's failure reason so the UI can surface it.
BOOST_FIXTURE_TEST_CASE( PNSDragArcRejectsNear180, PNS_TEST_FIXTURE )
{
    PNS::ROUTING_SETTINGS settings( nullptr, "" );
    m_router->LoadSettings( &settings );

    PNS::NET_HANDLE net = (PNS::NET_HANDLE) 1;

    auto makeArc = [&]( const EDA_ANGLE& aAngle ) -> PNS::ARC*
    {
        SHAPE_ARC sa( VECTOR2I( 0, 0 ), VECTOR2I( 1000000, 0 ), aAngle, 250000 );
        PNS::ARC* a = new PNS::ARC( sa, net );
        a->SetLayers( PNS_LAYER_RANGE( F_Cu ) );
        return a;
    };

    // Shallow arc: drag starts and no failure is reported.
    {
        std::unique_ptr<PNS::NODE> world( new PNS::NODE );
        world->SetMaxClearance( 10000000 );
        world->SetRuleResolver( &m_ruleResolver );

        PNS::ARC* arc = makeArc( EDA_ANGLE( 90, DEGREES_T ) );
        world->AddRaw( arc );

        PNS::DRAGGER dragger( m_router );
        dragger.SetWorld( world.get() );
        dragger.SetMode( PNS::DM_ARC );

        PNS::ITEM_SET items;
        items.Add( arc );

        m_router->SetFailureReason( wxEmptyString );
        BOOST_CHECK( dragger.Start( arc->Anchor( 0 ), items ) );
        BOOST_CHECK( m_router->FailureReason().IsEmpty() );

        world->KillChildren();
    }

    // Major arc (>= 180 deg): drag is refused with an explanatory failure reason.
    {
        std::unique_ptr<PNS::NODE> world( new PNS::NODE );
        world->SetMaxClearance( 10000000 );
        world->SetRuleResolver( &m_ruleResolver );

        PNS::ARC* arc = makeArc( EDA_ANGLE( 270, DEGREES_T ) );
        world->AddRaw( arc );

        PNS::DRAGGER dragger( m_router );
        dragger.SetWorld( world.get() );
        dragger.SetMode( PNS::DM_ARC );

        PNS::ITEM_SET items;
        items.Add( arc );

        m_router->SetFailureReason( wxEmptyString );
        BOOST_CHECK( !dragger.Start( arc->Anchor( 0 ), items ) );
        BOOST_CHECK( !m_router->FailureReason().IsEmpty() );

        world->KillChildren();
    }

    // Clockwise major arc (negative central angle): the magnitude is what matters, so
    // it must be refused just like its CCW counterpart.
    {
        std::unique_ptr<PNS::NODE> world( new PNS::NODE );
        world->SetMaxClearance( 10000000 );
        world->SetRuleResolver( &m_ruleResolver );

        PNS::ARC* arc = makeArc( EDA_ANGLE( -270, DEGREES_T ) );
        world->AddRaw( arc );

        PNS::DRAGGER dragger( m_router );
        dragger.SetWorld( world.get() );
        dragger.SetMode( PNS::DM_ARC );

        PNS::ITEM_SET items;
        items.Add( arc );

        m_router->SetFailureReason( wxEmptyString );
        BOOST_CHECK( !dragger.Start( arc->Anchor( 0 ), items ) );
        BOOST_CHECK( !m_router->FailureReason().IsEmpty() );

        world->KillChildren();
    }
}


static PNS::SEGMENT* makeTestTrack( const VECTOR2I& aStart, const VECTOR2I& aEnd, PNS::NET_HANDLE aNet )
{
    PNS::SEGMENT* track = new PNS::SEGMENT( SEG( aStart, aEnd ), aNet );

    track->SetWidth( 250000 );
    track->SetLayers( PNS_LAYER_RANGE( F_Cu ) );

    return track;
}


static std::unique_ptr<PNS::NODE> makeTestWorld( PNS::RULE_RESOLVER* aResolver )
{
    std::unique_ptr<PNS::NODE> world( new PNS::NODE );

    world->SetMaxClearance( 10000000 );
    world->SetRuleResolver( aResolver );

    return world;
}


// In walkaround mode a drag that cannot be solved at the cursor, here because the dragged track
// end lands inside another net's clearance, must leave the track at the closest point that can be
// solved instead of throwing the drag away and showing the original track again.
BOOST_FIXTURE_TEST_CASE( PNSDragWalkaroundStopsAtObstacle, PNS_TEST_FIXTURE )
{
    PNS::ROUTING_SETTINGS settings( nullptr, "" );
    settings.SetMode( PNS::RM_Walkaround );
    m_router->LoadSettings( &settings );

    PNS::NET_HANDLE net = (PNS::NET_HANDLE) 1;
    PNS::NET_HANDLE otherNet = (PNS::NET_HANDLE) 2;

    const VECTOR2I trackStart( 0, 0 );
    const VECTOR2I trackEnd( 5000000, 0 );
    const VECTOR2I obstaclePos( 8000000, 0 );

    std::unique_ptr<PNS::NODE> world = makeTestWorld( &m_ruleResolver );
    PNS::SEGMENT*              track = makeTestTrack( trackStart, trackEnd, net );
    PNS::SEGMENT*              obstacle = makeTestTrack( obstaclePos, obstaclePos + VECTOR2I( 0, 1000 ), otherNet );
    world->AddRaw( track );
    world->AddRaw( obstacle );

    // The dragged end is reachable until the two tracks are a clearance apart
    const int limit =
            obstaclePos.x - track->Width() / 2 - obstacle->Width() / 2 - m_ruleResolver.Clearance( track, obstacle );

    // Where the dragged end of the track is in the dragger's current solution, if it has one
    auto draggedEnd = [&]( PNS::DRAGGER& aDragger ) -> std::optional<VECTOR2I>
    {
        PNS::NODE::ITEM_VECTOR removed, added;
        aDragger.CurrentNode()->GetUpdatedItems( removed, added );

        if( removed.size() != 1 || added.size() != 1 || !added[0]->OfKind( PNS::ITEM::SEGMENT_T ) )
            return std::nullopt;

        BOOST_CHECK( !aDragger.CurrentNode()->CheckColliding( added[0] ) );

        const SEG& seg = static_cast<PNS::SEGMENT*>( added[0] )->Seg();

        return seg.A == trackStart ? seg.B : seg.A;
    };

    // The solution is valid and gets committed as it is shown, without resorting to highlighting collisions
    auto solutionIsValid = [&]( PNS::DRAGGER& aDragger )
    {
        bool dragStatus = false;

        return !aDragger.GetForceMarkObstaclesMode( &dragStatus ) && dragStatus;
    };

    auto startDrag = [&]( PNS::DRAGGER& aDragger )
    {
        PNS::ITEM_SET items;
        items.Add( track );

        aDragger.SetWorld( world.get() );
        aDragger.SetMode( PNS::DM_CORNER );
        BOOST_REQUIRE( aDragger.Start( trackEnd, items ) );
    };

    // The cursor creeps into the obstacle
    {
        PNS::DRAGGER dragger( m_router );
        startDrag( dragger );

        const VECTOR2I lastReachable( limit - 300000, 0 );

        BOOST_CHECK( dragger.Drag( lastReachable ) );
        BOOST_CHECK( draggedEnd( dragger ) == lastReachable );

        for( int overshoot : { 100000, 400000, 800000 } )
        {
            BOOST_TEST_CONTEXT( "overshoot " << overshoot )
            {
                BOOST_CHECK( !dragger.Drag( VECTOR2I( limit + overshoot, 0 ) ) );
                BOOST_CHECK( solutionIsValid( dragger ) );

                std::optional<VECTOR2I> end = draggedEnd( dragger );

                BOOST_REQUIRE( end.has_value() );
                BOOST_CHECK_EQUAL( end->y, 0 );
                BOOST_CHECK_LE( end->x, limit );
                BOOST_CHECK_GE( end->x, limit - 10000 );
            }
        }

        // Backing out of the obstacle follows the cursor again
        BOOST_CHECK( dragger.Drag( lastReachable ) );
        BOOST_CHECK( draggedEnd( dragger ) == lastReachable );
    }

    // The cursor jumps from far away straight into the obstacle
    {
        PNS::DRAGGER dragger( m_router );
        startDrag( dragger );

        BOOST_CHECK( dragger.Drag( trackEnd + VECTOR2I( 100000, 0 ) ) );
        BOOST_CHECK( !dragger.Drag( obstaclePos ) );
        BOOST_CHECK( solutionIsValid( dragger ) );

        std::optional<VECTOR2I> end = draggedEnd( dragger );

        BOOST_REQUIRE( end.has_value() );
        BOOST_CHECK_EQUAL( end->y, 0 );
        BOOST_CHECK_LE( end->x, limit );
        BOOST_CHECK_GE( end->x, limit - 10000 );
    }

    world->KillChildren();
}


// Several vias dragged at once move as a group and take their tracks along, in every router mode.
BOOST_FIXTURE_TEST_CASE( PNSDragMultipleVias, PNS_TEST_FIXTURE )
{
    PNS::NET_HANDLE net = (PNS::NET_HANDLE) 1;
    PNS::NET_HANDLE otherNet = (PNS::NET_HANDLE) 2;

    const PNS_LAYER_RANGE viaLayers( F_Cu, B_Cu );

    // Two vias of the same net joined by a track, one of them with a track leading away, and a
    // third via of another net with its own track.
    const VECTOR2I viaA( 0, 0 );
    const VECTOR2I viaB( 0, 2000000 );
    const VECTOR2I viaC( 2000000, 0 );
    const VECTOR2I stubA( -5000000, 0 );
    const VECTOR2I stubC( 2000000, -5000000 );
    const VECTOR2I delta( 1000000, 500000 );

    for( PNS::PNS_MODE mode : { PNS::RM_MarkObstacles, PNS::RM_Walkaround, PNS::RM_Shove } )
    {
        BOOST_TEST_CONTEXT( "router mode " << mode )
        {
            PNS::ROUTING_SETTINGS settings( nullptr, "" );
            settings.SetMode( mode );
            m_router->LoadSettings( &settings );

            std::unique_ptr<PNS::NODE> world = makeTestWorld( &m_ruleResolver );
            std::vector<PNS::VIA*>     vias;

            for( const auto& [pos, viaNet] : { std::pair{ viaB, net }, { viaC, otherNet }, { viaA, net } } )
            {
                vias.push_back( new PNS::VIA( pos, viaLayers, 600000, 300000, viaNet ) );
                world->AddRaw( vias.back() );
            }

            world->AddRaw( makeTestTrack( viaA, viaB, net ) );
            world->AddRaw( makeTestTrack( viaA, stubA, net ) );
            world->AddRaw( makeTestTrack( viaC, stubC, otherNet ) );

            PNS::ITEM_SET items;

            for( PNS::VIA* via : vias )
                items.Add( via );

            PNS::DRAGGER dragger( m_router );
            dragger.SetWorld( world.get() );
            dragger.SetMode( PNS::DM_ANY );

            // Picked up by via A, which isn't the first one in the set
            BOOST_REQUIRE( dragger.Start( viaA, items ) );
            BOOST_CHECK( dragger.Drag( viaA + delta ) );

            bool dragStatus = false;

            BOOST_CHECK( !dragger.GetForceMarkObstaclesMode( &dragStatus ) );
            BOOST_CHECK( dragStatus );

            PNS::NODE* node = dragger.CurrentNode();

            for( PNS::VIA* via : vias )
            {
                BOOST_CHECK( !node->FindViaByHandle( via->MakeHandle() ) );
                BOOST_CHECK( node->FindViaByHandle( PNS::VIA_HANDLE( via->Pos() + delta, viaLayers, via->Net() ) ) );
            }

            // The track starting at aFrom, which is expected to end at aTo
            auto trackFrom = [&]( const VECTOR2I& aFrom, const VECTOR2I& aTo, PNS::NET_HANDLE aNet )
                    -> std::optional<PNS::LINE>
            {
                const PNS::JOINT* joint = node->FindJoint( aFrom, F_Cu, aNet );

                if( !joint )
                    return std::nullopt;

                for( PNS::ITEM* item : joint->LinkList() )
                {
                    if( !item->OfKind( PNS::ITEM::SEGMENT_T ) )
                        continue;

                    PNS::LINE line = node->AssembleLine( static_cast<PNS::SEGMENT*>( item ) );

                    if( line.CPoint( 0 ) == aTo || line.CLastPoint() == aTo )
                        return line;
                }

                return std::nullopt;
            };

            // The tracks leading away still reach their vias
            BOOST_CHECK( trackFrom( stubA, viaA + delta, net ).has_value() );
            BOOST_CHECK( trackFrom( stubC, viaC + delta, otherNet ).has_value() );

            // The track between the two dragged vias moved along unchanged
            std::optional<PNS::LINE> joining = trackFrom( viaA + delta, viaB + delta, net );

            BOOST_REQUIRE( joining.has_value() );
            BOOST_CHECK_EQUAL( joining->SegmentCount(), 1 );

            PNS::NODE::ITEM_VECTOR removed, added;
            node->GetUpdatedItems( removed, added );

            for( PNS::ITEM* item : added )
                BOOST_CHECK( !node->CheckColliding( item ) );

            world->KillChildren();
        }

        // A row of unrelated vias dragged along itself by its own pitch: each via lands where
        // its neighbour was, which must not be mistaken for a collision.
        BOOST_TEST_CONTEXT( "row of vias, router mode " << mode )
        {
            std::unique_ptr<PNS::NODE> world = makeTestWorld( &m_ruleResolver );
            const VECTOR2I             pitch( 1500000, 0 );
            PNS::ITEM_SET              items;

            for( int i = 0; i < 3; i++ )
            {
                PNS::VIA* via = new PNS::VIA( pitch * i, viaLayers, 600000, 300000,
                                              (PNS::NET_HANDLE) (intptr_t) ( i + 1 ) );

                world->AddRaw( via );
                world->AddRaw( makeTestTrack( via->Pos(), via->Pos() + VECTOR2I( 0, 5000000 ), via->Net() ) );
                items.Add( via );
            }

            PNS::DRAGGER dragger( m_router );
            dragger.SetWorld( world.get() );
            dragger.SetMode( PNS::DM_ANY );

            BOOST_REQUIRE( dragger.Start( VECTOR2I( 0, 0 ), items ) );

            for( const VECTOR2I& step : { VECTOR2I( 750000, 0 ), pitch, VECTOR2I( -1500000, 0 ) } )
            {
                BOOST_CHECK( dragger.Drag( step ) );

                bool dragStatus = false;

                BOOST_CHECK( !dragger.GetForceMarkObstaclesMode( &dragStatus ) );
                BOOST_CHECK( dragStatus );

                PNS::NODE* node = dragger.CurrentNode();

                for( int i = 0; i < 3; i++ )
                {
                    PNS::VIA* via = node->FindViaByHandle(
                            PNS::VIA_HANDLE( pitch * i + step, viaLayers, (PNS::NET_HANDLE) (intptr_t) ( i + 1 ) ) );

                    BOOST_REQUIRE( via );
                    BOOST_CHECK( !node->CheckColliding( via ) );
                }
            }

            world->KillChildren();
        }
    }
}


// Base mock's NetCode() returns -1 for everything, which reads as unnetted; use a real net here
namespace
{
struct NETCODE_RULE_RESOLVER : public MOCK_RULE_RESOLVER
{
    int NetCode( PNS::NET_HANDLE aNet ) override { return aNet ? 1 : -1; }
};

PNS::ITEM* queryFinishAnchor( PNS::NODE& aWorld, const PNS::LINE& aTrack )
{
    PNS::TOPOLOGY   topo( &aWorld );
    VECTOR2I        anchorPoint;
    PNS_LAYER_RANGE anchorLayers;
    PNS::ITEM*      anchorItem = nullptr;

    BOOST_REQUIRE( topo.NearestUnconnectedAnchorPoint( &aTrack, anchorPoint, anchorLayers,
                                                       anchorItem ) );
    return anchorItem;
}
} // namespace


// F-key finish adds the track to a temporary branch node; a joint linking only to that
// track must still yield a persistent-world anchor, not a dangling branch pointer
//
// Regression test for https://gitlab.com/kicad/code/kicad/-/issues/24985
BOOST_FIXTURE_TEST_CASE( PNSFinishAnchorNoDanglingBranchItem, PNS_TEST_FIXTURE )
{
    NETCODE_RULE_RESOLVER resolver;

    PNS::NODE world;
    world.SetMaxClearance( 10000000 );
    world.SetRuleResolver( &resolver );

    PNS::NET_HANDLE net = (PNS::NET_HANDLE) 1;

    // Persistent unconnected target on the same net, away from the track
    PNS::SEGMENT* target = new PNS::SEGMENT( SEG( VECTOR2I( 10000000, 10000000 ),
                                                 VECTOR2I( 12000000, 10000000 ) ), net );
    target->SetWidth( 250000 );
    target->SetLayers( PNS_LAYER_RANGE( F_Cu ) );
    world.AddRaw( target );

    // Closed loop; end joint's two links are both owned by the temporary branch node
    PNS::LINE track;
    track.SetLayers( PNS_LAYER_RANGE( F_Cu ) );
    track.SetNet( net );
    track.SetWidth( 250000 );
    track.Line().Append( VECTOR2I( 0, 0 ) );
    track.Line().Append( VECTOR2I( 2000000, 0 ) );
    track.Line().Append( VECTOR2I( 2000000, 2000000 ) );
    track.Line().Append( VECTOR2I( 0, 2000000 ) );
    track.Line().Append( VECTOR2I( 0, 0 ) );

    // Anchor must be the persistent target, never a link owned by the destroyed temp branch
    BOOST_CHECK_EQUAL( queryFinishAnchor( world, track ), target );
}


// ConnectedJoints must cross arcs when subtracting the track; stopping at an arc left
// temporary primitives beyond it selectable as the anchor, reviving the dangling pointer
//
// Regression test for https://gitlab.com/kicad/code/kicad/-/issues/24985
BOOST_FIXTURE_TEST_CASE( PNSFinishAnchorCrossesArcInConnectivity, PNS_TEST_FIXTURE )
{
    NETCODE_RULE_RESOLVER resolver;

    PNS::NODE world;
    world.SetMaxClearance( 10000000 );
    world.SetRuleResolver( &resolver );

    PNS::NET_HANDLE net = (PNS::NET_HANDLE) 1;

    // Farther from the track end than its own far segment, wins only once that's subtracted
    PNS::SEGMENT* target = new PNS::SEGMENT( SEG( VECTOR2I( 7000000, 0 ),
                                                 VECTOR2I( 8000000, 0 ) ), net );
    target->SetWidth( 250000 );
    target->SetLayers( PNS_LAYER_RANGE( F_Cu ) );
    world.AddRaw( target );

    // Segment-arc-segment track; far segment lies across the arc, so connectivity must cross it
    PNS::LINE track;
    track.SetLayers( PNS_LAYER_RANGE( F_Cu ) );
    track.SetNet( net );
    track.SetWidth( 250000 );
    track.Line().Append( VECTOR2I( 0, 0 ) );
    track.Line().Append( VECTOR2I( 1000000, 0 ) );
    track.Line().Append( SHAPE_ARC( VECTOR2I( 1000000, 0 ), VECTOR2I( 1500000, 500000 ),
                                    VECTOR2I( 2000000, 0 ), 0 ) );
    track.Line().Append( VECTOR2I( 3000000, 0 ) );

    // Anchor must be the persistent target, not a branch-owned primitive across the arc
    BOOST_CHECK_EQUAL( queryFinishAnchor( world, track ), target );
}


// Regression tests for issues #18658 and #24132. Physical clearance rules must be
// enforced for same-net and free-pad pairs without disturbing the fast path on
// boards that do not define them.

namespace
{
PNS::VIA* makeVia( const VECTOR2I& aPos, PNS::NET_HANDLE aNet )
{
    PNS::VIA* v = new PNS::VIA( aPos, PNS_LAYER_RANGE( F_Cu, B_Cu ), 50000, 10000 );
    v->SetNet( aNet );
    return v;
}

PNS::SOLID* makePad( const VECTOR2I& aPos, PNS::NET_HANDLE aNet, bool aFreePad = false )
{
    PNS::SOLID* s = new PNS::SOLID;
    s->SetShape( new SHAPE_CIRCLE( aPos, 250000 ) );
    s->SetPos( aPos );
    s->SetLayers( PNS_LAYER_RANGE( F_Cu ) );
    s->SetNet( aNet );
    s->SetIsFreePad( aFreePad );
    return s;
}
} // namespace


// Cross-net via vs via with no physical rules: ordinary CT_CLEARANCE applies.
BOOST_FIXTURE_TEST_CASE( PNSCrossNetViaViaElectricalClearanceBaseline, PNS_TEST_FIXTURE )
{
    std::unique_ptr<PNS::NODE> world( new PNS::NODE );
    world->SetMaxClearance( 10000000 );
    world->SetRuleResolver( &m_ruleResolver );

    PNS::VIA* v1 = makeVia( VECTOR2I( 0, 0 ), (PNS::NET_HANDLE) 1 );
    PNS::VIA* v2 = makeVia( VECTOR2I( 0, 100000 ), (PNS::NET_HANDLE) 2 );
    world->AddRaw( v1 );
    world->AddRaw( v2 );

    m_ruleResolver.m_defaultClearance = 1000000;

    PNS::NODE::OBSTACLES obstacles;
    world->QueryColliding( v1, obstacles );

    BOOST_CHECK_GE( obstacles.size(), (size_t) 1 );
}


// Same-net via vs via with no physical rules: fast path keeps clearance = -1.
BOOST_FIXTURE_TEST_CASE( PNSSameNetNoPhysicalRulesFastPathNoCollision, PNS_TEST_FIXTURE )
{
    std::unique_ptr<PNS::NODE> world( new PNS::NODE );
    world->SetMaxClearance( 10000000 );
    world->SetRuleResolver( &m_ruleResolver );

    PNS::NET_HANDLE net = (PNS::NET_HANDLE) 1;
    world->AddRaw( makeVia( VECTOR2I( 0, 0 ), net ) );
    PNS::VIA* v1 = makeVia( VECTOR2I( 0, 100000 ), net );
    world->AddRaw( v1 );

    m_ruleResolver.m_hasUserPhysicalRules = false;
    m_ruleResolver.m_defaultClearance = 1000000;

    PNS::NODE::OBSTACLES obstacles;
    world->QueryColliding( v1, obstacles );

    BOOST_CHECK_EQUAL( obstacles.size(), (size_t) 0 );
}


// Same-net via vs via with a matching physical_clearance rule: collision reported.
// Regression scenario for issues #18658 and #24132.
BOOST_FIXTURE_TEST_CASE( PNSSameNetWithPhysicalRuleCollides, PNS_TEST_FIXTURE )
{
    std::unique_ptr<PNS::NODE> world( new PNS::NODE );
    world->SetMaxClearance( 10000000 );
    world->SetRuleResolver( &m_ruleResolver );

    PNS::NET_HANDLE net = (PNS::NET_HANDLE) 1;
    world->AddRaw( makeVia( VECTOR2I( 0, 0 ), net ) );
    PNS::VIA* v1 = makeVia( VECTOR2I( 0, 100000 ), net );
    world->AddRaw( v1 );

    m_ruleResolver.m_hasUserPhysicalRules = true;
    m_ruleResolver.m_defaultPhysicalClearance = 1000000;

    PNS::NODE::OBSTACLES obstacles;
    world->QueryColliding( v1, obstacles );

    BOOST_CHECK_GE( obstacles.size(), (size_t) 1 );
    if( !obstacles.empty() )
        BOOST_CHECK_EQUAL( obstacles.begin()->m_clearance, 1000000 );
}


// Free pad vs cross-net pair, no physical rules: fast path applies.
BOOST_FIXTURE_TEST_CASE( PNSFreePadNoPhysicalRulesFastPath, PNS_TEST_FIXTURE )
{
    std::unique_ptr<PNS::NODE> world( new PNS::NODE );
    world->SetMaxClearance( 10000000 );
    world->SetRuleResolver( &m_ruleResolver );

    PNS::SOLID* freePad = makePad( VECTOR2I( 0, 0 ), (PNS::NET_HANDLE) 1, /*aFreePad=*/true );
    PNS::VIA*   v = makeVia( VECTOR2I( 0, 100000 ), (PNS::NET_HANDLE) 2 );
    world->AddRaw( freePad );
    world->AddRaw( v );

    m_ruleResolver.m_hasUserPhysicalRules = false;
    m_ruleResolver.m_defaultClearance = 1000000;

    PNS::NODE::OBSTACLES obstacles;
    world->QueryColliding( v, obstacles );

    BOOST_CHECK_EQUAL( obstacles.size(), (size_t) 0 );
}


// Free pad vs cross-net pair, physical rules present but no match: safety net must
// keep free pads from reporting collisions just because the board has a physical
// rule somewhere.
BOOST_FIXTURE_TEST_CASE( PNSFreePadSafetyNet, PNS_TEST_FIXTURE )
{
    std::unique_ptr<PNS::NODE> world( new PNS::NODE );
    world->SetMaxClearance( 10000000 );
    world->SetRuleResolver( &m_ruleResolver );

    PNS::SOLID* freePad = makePad( VECTOR2I( 0, 0 ), (PNS::NET_HANDLE) 1, /*aFreePad=*/true );
    PNS::VIA*   v = makeVia( VECTOR2I( 0, 100000 ), (PNS::NET_HANDLE) 2 );
    world->AddRaw( freePad );
    world->AddRaw( v );

    m_ruleResolver.m_hasUserPhysicalRules = true;
    m_ruleResolver.m_defaultPhysicalClearance = 0; // rule does not match
    m_ruleResolver.m_defaultClearance = 1000000;   // would collide if !sameNet block runs

    PNS::NODE::OBSTACLES obstacles;
    world->QueryColliding( v, obstacles );

    BOOST_CHECK_EQUAL( obstacles.size(), (size_t) 0 );
}


// Free pad with a matching physical_clearance rule: collision reported.
BOOST_FIXTURE_TEST_CASE( PNSFreePadPhysicalRuleEnforced, PNS_TEST_FIXTURE )
{
    std::unique_ptr<PNS::NODE> world( new PNS::NODE );
    world->SetMaxClearance( 10000000 );
    world->SetRuleResolver( &m_ruleResolver );

    PNS::SOLID* freePad = makePad( VECTOR2I( 0, 0 ), (PNS::NET_HANDLE) 1, /*aFreePad=*/true );
    PNS::VIA*   v = makeVia( VECTOR2I( 0, 100000 ), (PNS::NET_HANDLE) 2 );
    world->AddRaw( freePad );
    world->AddRaw( v );

    m_ruleResolver.m_hasUserPhysicalRules = true;
    m_ruleResolver.m_defaultPhysicalClearance = 1000000;

    PNS::NODE::OBSTACLES obstacles;
    world->QueryColliding( v, obstacles );

    BOOST_CHECK_GE( obstacles.size(), (size_t) 1 );
}


// Same-net via vs pad with a matching physical_hole_clearance rule. Covers the
// drill-into-pad half of issue #24132 and exercises CT_PHYSICAL_HOLE_CLEARANCE.
BOOST_FIXTURE_TEST_CASE( PNSSameNetPhysicalHoleClearance, PNS_TEST_FIXTURE )
{
    std::unique_ptr<PNS::NODE> world( new PNS::NODE );
    world->SetMaxClearance( 10000000 );
    world->SetRuleResolver( &m_ruleResolver );

    PNS::NET_HANDLE net = (PNS::NET_HANDLE) 1;
    PNS::SOLID*     pad = makePad( VECTOR2I( 0, 0 ), net );
    PNS::VIA*       via = makeVia( VECTOR2I( 0, 100000 ), net );
    world->AddRaw( pad );
    world->AddRaw( via );

    m_ruleResolver.m_hasUserPhysicalRules = true;
    m_ruleResolver.m_defaultPhysicalHoleClearance = 1000000;

    PNS::NODE::OBSTACLES obstacles;
    world->QueryColliding( via, obstacles );

    BOOST_CHECK_GE( obstacles.size(), (size_t) 1 );
}


BOOST_FIXTURE_TEST_CASE( PNSSameNetSafetyNetOnOverlap, PNS_TEST_FIXTURE )
{
    std::unique_ptr<PNS::NODE> world( new PNS::NODE );
    world->SetMaxClearance( 10000000 );
    world->SetRuleResolver( &m_ruleResolver );

    PNS::NET_HANDLE net = (PNS::NET_HANDLE) 1;
    world->AddRaw( makeVia( VECTOR2I( 0, 0 ), net ) );
    PNS::VIA* v1 = makeVia( VECTOR2I( 0, 30000 ), net ); // overlaps the first via
    world->AddRaw( v1 );

    m_ruleResolver.m_hasUserPhysicalRules = true;
    m_ruleResolver.m_defaultPhysicalClearance = 0;

    PNS::NODE::OBSTACLES obstacles;
    world->QueryColliding( v1, obstacles );

    BOOST_CHECK_EQUAL( obstacles.size(), (size_t) 0 );
}


// Same-net pad+via with both physical_clearance and physical_hole_clearance
// matching: the resolver returns max across the two query points.
BOOST_FIXTURE_TEST_CASE( PNSBothPhysicalConstraintsMaxWins, PNS_TEST_FIXTURE )
{
    std::unique_ptr<PNS::NODE> world( new PNS::NODE );
    world->SetMaxClearance( 10000000 );
    world->SetRuleResolver( &m_ruleResolver );

    PNS::NET_HANDLE net = (PNS::NET_HANDLE) 1;
    PNS::SOLID*     pad = makePad( VECTOR2I( 0, 0 ), net );
    PNS::VIA*       via = makeVia( VECTOR2I( 0, 100000 ), net );
    world->AddRaw( pad );
    world->AddRaw( via );

    m_ruleResolver.m_hasUserPhysicalRules = true;
    m_ruleResolver.m_defaultPhysicalClearance = 100000;
    m_ruleResolver.m_defaultPhysicalHoleClearance = 2000000;

    PNS::NODE::OBSTACLES obstacles;
    world->QueryColliding( via, obstacles );

    BOOST_CHECK_GE( obstacles.size(), (size_t) 1 );

    // The recursive collideSimple call for the via's hole inserts a separate OBSTACLE
    // with the max-accumulated clearance, so look across all entries rather than
    // relying on std::set ordering (which is by pointer).
    int maxClearance = 0;
    for( const PNS::OBSTACLE& obs : obstacles )
        maxClearance = std::max( maxClearance, obs.m_clearance );
    BOOST_CHECK_EQUAL( maxClearance, 2000000 );
}


// Diff pair vias must respect copper-to-hole clearance, not just copper-to-copper and
// hole-to-hole. EffectiveDiffPairViaGap() is the copper-edge-to-copper-edge distance the
// placer fits vias to; it converts each clearance rule to that reference by subtracting the
// annular ring(s) of via copper that sit between a hole edge and the copper edge.
//
// Regression test for https://gitlab.com/kicad/code/kicad/-/issues/21623 where the placer
// ignored copper-to-hole clearance and produced DRC violations on diff pair vias.
BOOST_AUTO_TEST_CASE( PNSDiffPairViaGapCopperToHoleClearance )
{
    PNS::SIZES_SETTINGS sizes;

    // 600um copper diameter over a 300um drill leaves a 150um annular ring.
    sizes.SetViaDiameter( 600000 );
    sizes.SetViaDrill( 300000 );
    sizes.SetDiffPairViaGapSameAsTraceGap( false );

    BOOST_CHECK_EQUAL( sizes.GetDiffPairCopperToHole(), 0 );

    // Copper-to-hole binds because 400um from a hole edge to the neighbour's copper edge is
    // 400000 - 150000 = 250000 copper-to-copper, exceeding both other rules.
    sizes.SetDiffPairViaGap( 200000 );
    sizes.SetDiffPairHoleToHole( 500000 ); // 500000 - 300000 = 200000 copper-to-copper
    sizes.SetDiffPairCopperToHole( 400000 );

    BOOST_CHECK_EQUAL( sizes.GetDiffPairCopperToHole(), 400000 );
    BOOST_CHECK_EQUAL( sizes.EffectiveDiffPairViaGap(), 250000 );

    // Hole-to-hole binds when it is the largest converted rule.
    sizes.SetDiffPairHoleToHole( 900000 ); // 900000 - 300000 = 600000 copper-to-copper
    BOOST_CHECK_EQUAL( sizes.EffectiveDiffPairViaGap(), 600000 );

    // Plain copper-to-copper gap binds when the hole-based rules are slack.
    sizes.SetDiffPairHoleToHole( 0 );
    sizes.SetDiffPairCopperToHole( 0 );
    BOOST_CHECK_EQUAL( sizes.EffectiveDiffPairViaGap(), 200000 );
}


// Collapsing a padstack via's layer range for the violation highlight orphaned its
// layer-indexed shapes. Layer 2 is required here: 0, 1 and 5 resolve by accident.
//
// Regression test for https://gitlab.com/kicad/code/kicad/-/issues/25139
namespace
{
class PADSTACK_VIA_IFACE : public MOCK_PNS_KICAD_IFACE
{
public:
    PADSTACK_VIA_IFACE( PNS_TEST_FIXTURE* aFixture ) :
            MOCK_PNS_KICAD_IFACE( aFixture )
    {
    }

    void SyncWorld( PNS::NODE* aWorld ) override
    {
        aWorld->SetMaxClearance( 10000000 );
        aWorld->SetRuleResolver( GetRuleResolver() );

        auto via = std::make_unique<PNS::VIA>( VECTOR2I( 0, 0 ), PNS_LAYER_RANGE( 0, 5 ), 400000, 100000,
                                               (PNS::NET_HANDLE) 1, VIATYPE::THROUGH );
        via->SetStackMode( PNS::VIA::STACK_MODE::FRONT_INNER_BACK );
        via->SetDiameter( 0, 400000 );
        via->SetDiameter( 1, 450000 );
        via->SetDiameter( 5, 400000 );

        aWorld->Add( std::move( via ) );
    }

    void DisplayItem( const PNS::ITEM* aItem, int aClearance, bool aEdit = false, int aFlags = 0 ) override
    {
        if( !aItem->OfKind( PNS::ITEM::VIA_T ) )
            return;

        m_viasDisplayed++;

        if( !aItem->Shape( -1 ) )
            m_nullShapes++;
    }

    int m_viasDisplayed = 0;
    int m_nullShapes = 0;
};
} // namespace


BOOST_FIXTURE_TEST_CASE( PNSMarkViolationsKeepsPadstackViaShape, PNS_TEST_FIXTURE )
{
    PADSTACK_VIA_IFACE    iface( this );
    PNS::ROUTING_SETTINGS settings( nullptr, "" );
    PNS::SIZES_SETTINGS   sizes;

    m_router->SetInterface( &iface );
    m_router->LoadSettings( &settings );
    m_router->SetMode( PNS::PNS_MODE_ROUTE_SINGLE );

    sizes.SetTrackWidth( 200000 );
    sizes.SetBoardMinTrackWidth( 100000 );
    m_router->UpdateSizes( sizes );

    m_router->SyncWorld();

    BOOST_REQUIRE( !m_router->StartRouting( VECTOR2I( 300000, 0 ), nullptr, 2 ) );

    BOOST_REQUIRE_MESSAGE( iface.m_viasDisplayed > 0, "Via was not highlighted as a violation" );
    BOOST_CHECK_MESSAGE( iface.m_nullShapes == 0, "Highlighted front/inner/back via has no resolvable shape" );
}


namespace
{
// A track of another net that comes in diagonally and carries on horizontally along y = 0
class PARALLEL_TRACK_IFACE : public MOCK_PNS_KICAD_IFACE
{
public:
    PARALLEL_TRACK_IFACE( PNS_TEST_FIXTURE* aFixture ) :
            MOCK_PNS_KICAD_IFACE( aFixture )
    {
    }

    void SyncWorld( PNS::NODE* aWorld ) override
    {
        aWorld->SetMaxClearance( 10000000 );
        aWorld->SetRuleResolver( GetRuleResolver() );

        for( const SEG& seg : { SEG( VECTOR2I( -40000000, 50000000 ), VECTOR2I( 10000000, 0 ) ),
                                SEG( VECTOR2I( 10000000, 0 ), VECTOR2I( 60000000, 0 ) ) } )
        {
            auto track = std::make_unique<PNS::SEGMENT>( seg, (PNS::NET_HANDLE) 2 );
            track->SetWidth( 127000 );
            track->SetLayers( PNS_LAYER_RANGE( F_Cu ) );
            aWorld->Add( std::move( track ) );
        }
    }
};
} // namespace


// A track routed in walkaround mode along another one has to stay with the cursor while the
// cursor is over that other track, instead of now and then being cut back to where it started
// to follow it.
BOOST_FIXTURE_TEST_CASE( PNSWalkaroundHeadFollowsCursorOverObstacle, PNS_TEST_FIXTURE )
{
    PARALLEL_TRACK_IFACE  iface( this );
    PNS::ROUTING_SETTINGS settings( nullptr, "" );
    PNS::SIZES_SETTINGS   sizes;

    settings.SetMode( PNS::RM_Walkaround );
    m_router->SetInterface( &iface );
    m_router->LoadSettings( &settings );
    m_router->SetMode( PNS::PNS_MODE_ROUTE_SINGLE );

    sizes.SetTrackWidth( 127000 );
    sizes.SetBoardMinTrackWidth( 100000 );
    m_router->UpdateSizes( sizes );

    m_ruleResolver.m_defaultClearance = 90000;
    m_router->SyncWorld();

    // As close as the centre of the new track gets to that of the other one
    const int reach = 127000 + m_ruleResolver.m_defaultClearance;
    const int cursorX = 30000000;

    BOOST_REQUIRE( m_router->StartRouting( VECTOR2I( -1000000, 10000000 ), nullptr, F_Cu ) );

    auto routedEnd = [&]( const VECTOR2I& aCursor )
    {
        m_router->Move( aCursor, nullptr );
        return m_router->Placer()->CurrentEnd();
    };

    // Come alongside the other track, above it
    BOOST_CHECK( routedEnd( VECTOR2I( 12000000, -500000 ) ) == VECTOR2I( 12000000, -500000 ) );
    BOOST_CHECK( routedEnd( VECTOR2I( cursorX, -400000 ) ) == VECTOR2I( cursorX, -400000 ) );

    // Then move the cursor down onto it and across
    for( int y = -reach + 5000; y < reach - 5000; y += 5000 )
    {
        BOOST_TEST_CONTEXT( "cursor at y = " << y )
        {
            VECTOR2I end = routedEnd( VECTOR2I( cursorX, y ) );

            BOOST_CHECK_EQUAL( end.x, cursorX );
            BOOST_CHECK_LE( end.y, -reach );
            BOOST_CHECK_GE( end.y, -reach - 10000 );
        }
    }

    m_router->StopRouting();
}


// Two parallel tracks dragged together by their last segments.  One ends on a pad and has to
// stay attached to it, the other ends in the middle of nowhere and that loose end has to come
// along with its segment instead of staying behind.
BOOST_FIXTURE_TEST_CASE( PNSMultiDragMovesLooseTrackEnd, PNS_TEST_FIXTURE )
{
    const PNS::NET_HANDLE net1 = (PNS::NET_HANDLE) 1;
    const PNS::NET_HANDLE net2 = (PNS::NET_HANDLE) 2;

    const VECTOR2I padEnd( 0, 10000000 );
    const VECTOR2I looseEnd( 500000, 1000000 );
    const int      dragBy = -400000;

    m_ruleResolver.m_defaultClearance = 100000;

    for( PNS::PNS_MODE mode : { PNS::RM_MarkObstacles, PNS::RM_Walkaround, PNS::RM_Shove } )
    {
        BOOST_TEST_CONTEXT( "router mode " << mode )
        {
            PNS::ROUTING_SETTINGS settings( nullptr, "" );
            settings.SetMode( mode );
            m_router->LoadSettings( &settings );

            std::unique_ptr<PNS::NODE> world( new PNS::NODE );
            world->SetMaxClearance( 10000000 );
            world->SetRuleResolver( &m_ruleResolver );

            auto addTrack = [&]( const VECTOR2I& aA, const VECTOR2I& aB, PNS::NET_HANDLE aNet )
            {
                PNS::SEGMENT* seg = new PNS::SEGMENT( SEG( aA, aB ), aNet );
                seg->SetWidth( 200000 );
                seg->SetLayers( PNS_LAYER_RANGE( F_Cu ) );
                world->AddRaw( seg );
                return seg;
            };

            // The pad's anchor is not where the track ends, the track merely ends inside the pad
            PNS::SOLID* pad = new PNS::SOLID;
            pad->SetPos( padEnd + VECTOR2I( 0, 300000 ) );
            pad->SetShape( new SHAPE_CIRCLE( pad->Pos(), 500000 ) );
            pad->SetLayers( PNS_LAYER_RANGE( F_Cu ) );
            pad->SetNet( net1 );
            world->AddRaw( pad );

            addTrack( VECTOR2I( 5000000, -5000000 ), VECTOR2I( 0, 0 ), net1 );
            PNS::SEGMENT* toPad = addTrack( VECTOR2I( 0, 0 ), padEnd, net1 );

            addTrack( VECTOR2I( 5500000, -5000000 ), VECTOR2I( 500000, 0 ), net2 );
            PNS::SEGMENT* stub = addTrack( VECTOR2I( 500000, 0 ), looseEnd, net2 );

            PNS::MULTI_DRAGGER dragger( m_router );
            dragger.SetWorld( world.get() );

            PNS::ITEM_SET items;
            items.Add( toPad );
            items.Add( stub );

            const VECTOR2I grab( 0, 5000000 );

            BOOST_REQUIRE( dragger.Start( grab, items ) );
            BOOST_CHECK( dragger.Drag( grab + VECTOR2I( dragBy / 2, 0 ) ) );
            BOOST_CHECK( dragger.Drag( grab + VECTOR2I( dragBy, 0 ) ) );

            PNS::NODE* node = dragger.CurrentNode();
            BOOST_REQUIRE( node );

            // The loose end moved by as much as the cursor did, nothing is left where it was
            BOOST_CHECK( !node->FindJoint( looseEnd, F_Cu, net2 ) );

            const PNS::JOINT* movedEnd =
                    node->FindJoint( looseEnd + VECTOR2I( dragBy, 0 ), F_Cu, net2 );

            BOOST_REQUIRE( movedEnd );
            BOOST_REQUIRE( movedEnd->IsTrivialEndpoint() );

            PNS::LINE moved =
                    node->AssembleLine( static_cast<PNS::LINKED_ITEM*>( movedEnd->LinkList()[0] ) );

            // Still a diagonal and a vertical stub, no jog back
            BOOST_CHECK_EQUAL( moved.SegmentCount(), 2 );

            // The other track still ends in its pad
            const PNS::JOINT* atPad = node->FindJoint( padEnd, F_Cu, net1 );

            BOOST_REQUIRE( atPad );
            BOOST_CHECK_EQUAL( atPad->LinkCount( PNS::ITEM::SEGMENT_T ), 1 );

            world->KillChildren();
        }
    }
}


// The two tracks of a differential pair dragged together across a via in walkaround mode.  They
// have to pass the via on the same side, whatever the cursor position, instead of one going round it on the left
// and the other on the right.
BOOST_FIXTURE_TEST_CASE( PNSMultiDragWalksAroundAsBundle, PNS_TEST_FIXTURE )
{
    const PNS::NET_HANDLE net1 = (PNS::NET_HANDLE) 1;
    const PNS::NET_HANDLE net2 = (PNS::NET_HANDLE) 2;
    const PNS::NET_HANDLE net3 = (PNS::NET_HANDLE) 3;

    const VECTOR2I viaPos( 2000000, 0 );
    const int      pitch = 500000;

    m_ruleResolver.m_defaultClearance = 100000;
    m_ruleResolver.m_dpCoupledNets[net1] = net2;
    m_ruleResolver.m_dpCoupledNets[net2] = net1;

    PNS::ROUTING_SETTINGS settings( nullptr, "" );
    settings.SetMode( PNS::RM_Walkaround );
    m_router->LoadSettings( &settings );

    std::unique_ptr<PNS::NODE> world( new PNS::NODE );
    world->SetMaxClearance( 10000000 );
    world->SetRuleResolver( &m_ruleResolver );

    PNS::VIA* via = new PNS::VIA( viaPos, PNS_LAYER_RANGE( F_Cu, B_Cu ), 600000, 300000 );
    via->SetNet( net3 );
    world->AddRaw( via );

    // Both tracks come in diagonally, run down in parallel and leave diagonally again
    auto addTrack = [&]( int aX, PNS::NET_HANDLE aNet )
    {
        const VECTOR2I pts[] = { VECTOR2I( aX - 3000000, -13000000 ), VECTOR2I( aX, -10000000 ),
                                 VECTOR2I( aX, 10000000 ), VECTOR2I( aX - 3000000, 13000000 ) };
        PNS::SEGMENT*  middle = nullptr;

        for( int i = 0; i < 3; i++ )
        {
            PNS::SEGMENT* seg = new PNS::SEGMENT( SEG( pts[i], pts[i + 1] ), aNet );
            seg->SetWidth( 200000 );
            seg->SetLayers( PNS_LAYER_RANGE( F_Cu ) );
            world->AddRaw( seg );

            if( i == 1 )
                middle = seg;
        }

        return middle;
    };

    PNS::ITEM_SET items;
    items.Add( addTrack( 0, net1 ) );
    items.Add( addTrack( pitch, net2 ) );

    // Where a track crosses the horizontal line through the via: -1 left of it, 1 right of it,
    // 0 when it's on both sides or doesn't get there
    auto sideOfVia = [&]( PNS::NODE* aNode, PNS::NET_HANDLE aNet )
    {
        std::set<PNS::ITEM*> netItems;
        aNode->AllItemsInNet( aNet, netItems );

        int side = 0;
        int crossings = 0;

        for( PNS::ITEM* item : netItems )
        {
            if( !item->OfKind( PNS::ITEM::SEGMENT_T ) )
                continue;

            const SEG seg = static_cast<PNS::SEGMENT*>( item )->Seg();

            if( std::min( seg.A.y, seg.B.y ) > viaPos.y || std::max( seg.A.y, seg.B.y ) < viaPos.y )
                continue;

            for( const VECTOR2I& pt : { seg.A, seg.B } )
            {
                crossings++;
                side += pt.x < viaPos.x ? -1 : 1;
            }
        }

        if( crossings == 0 || std::abs( side ) != crossings )
            return 0;

        return side < 0 ? -1 : 1;
    };

    const VECTOR2I grab( 0, 5000000 );

    // Move the first track from well left of the via to well right of it
    for( int x = 500000; x <= 3500000; x += 50000 )
    {
        BOOST_TEST_CONTEXT( "cursor at x = " << x )
        {
            PNS::MULTI_DRAGGER dragger( m_router );
            dragger.SetWorld( world.get() );

            BOOST_REQUIRE( dragger.Start( grab, items ) );
            BOOST_REQUIRE( dragger.Drag( grab + VECTOR2I( x, 0 ) ) );

            PNS::NODE* node = dragger.CurrentNode();
            BOOST_REQUIRE( node );

            const int side1 = sideOfVia( node, net1 );
            const int side2 = sideOfVia( node, net2 );

            BOOST_CHECK_NE( side1, 0 );
            BOOST_CHECK_EQUAL( side1, side2 );

            world->KillChildren();
        }
    }
}


namespace
{
// A single arc track of another net
class ARC_TRACK_IFACE : public MOCK_PNS_KICAD_IFACE
{
public:
    ARC_TRACK_IFACE( PNS_TEST_FIXTURE* aFixture, const SHAPE_ARC& aArc ) :
            MOCK_PNS_KICAD_IFACE( aFixture ),
            m_arc( aArc )
    {
    }

    void SyncWorld( PNS::NODE* aWorld ) override
    {
        aWorld->SetMaxClearance( 10000000 );
        aWorld->SetRuleResolver( GetRuleResolver() );

        auto arc = std::make_unique<PNS::ARC>( m_arc, (PNS::NET_HANDLE) 2 );
        arc->SetLayers( PNS_LAYER_RANGE( F_Cu ) );
        aWorld->Add( std::move( arc ) );
    }

private:
    SHAPE_ARC m_arc;
};
} // namespace


// A track routed in walkaround mode past an arc has to reach the cursor wherever there is room
// for it, and has to keep its clearance to the arc on the way.
BOOST_FIXTURE_TEST_CASE( PNSWalkaroundReachesCursorPastArc, PNS_TEST_FIXTURE )
{
    const int width = 200000;
    const int clearance = 200000;
    const int radius = 3000000;

    // A quarter circle around the origin, bulging towards -y
    VECTOR2I p0( -radius, 0 );
    RotatePoint( p0, -ANGLE_45 );

    SHAPE_ARC arc( VECTOR2I( 0, 0 ), p0, ANGLE_90, width );
    BOOST_REQUIRE_LT( arc.GetArcMid().y, -radius + 10 );

    ARC_TRACK_IFACE       iface( this, arc );
    PNS::ROUTING_SETTINGS settings( nullptr, "" );
    PNS::SIZES_SETTINGS   sizes;

    settings.SetMode( PNS::RM_Walkaround );
    m_router->SetInterface( &iface );
    m_router->LoadSettings( &settings );
    m_router->SetMode( PNS::PNS_MODE_ROUTE_SINGLE );

    sizes.SetTrackWidth( width );
    sizes.SetBoardMinTrackWidth( 100000 );
    m_router->UpdateSizes( sizes );

    m_ruleResolver.m_defaultClearance = clearance;
    m_router->SyncWorld();

    int reachable = 0;

    for( int y = -3600000; y <= 600000; y += 100000 )
    {
        BOOST_REQUIRE( m_router->StartRouting( VECTOR2I( -6000000, y ), nullptr, F_Cu ) );

        for( int x = -5500000; x <= 6000000; x += 250000 )
        {
            const VECTOR2I cursor( x, y );
            m_router->Move( cursor, nullptr );

            BOOST_TEST_CONTEXT( "cursor at " << x << ", " << y )
            {
                // Leave some room for the walkaround path not following the arc exactly
                if( !arc.Collide( SEG( cursor, cursor ), clearance + width / 2 + 20000 ) )
                {
                    reachable++;
                    BOOST_CHECK_EQUAL( m_router->Placer()->CurrentEnd(), cursor );
                }

                const PNS::LINE trace = static_cast<PNS::LINE_PLACER*>( m_router->Placer() )->Trace();

                for( int i = 0; i < trace.SegmentCount(); i++ )
                    BOOST_CHECK( !arc.Collide( trace.CSegment( i ), clearance + width / 2 - 10 ) );
            }
        }

        m_router->StopRouting();
    }

    BOOST_CHECK_GT( reachable, 1000 );
}


namespace
{
// A vertical track and a via of two other nets, on either side of where the tests put their via
class VIA_NEIGHBOURS_IFACE : public MOCK_PNS_KICAD_IFACE
{
public:
    static constexpr int TRACK_X = 1000000;
    static constexpr int TRACK_WIDTH = 100000;
    static constexpr int VIA_X = -1000000;
    static constexpr int VIA_DIAMETER = 250000;
    static constexpr int VIA_DRILL = 150000;

    // Router layers, which unlike the board ones are numbered from top to bottom
    static constexpr int TOP = 0;
    static constexpr int BOTTOM = 1;

    VIA_NEIGHBOURS_IFACE( PNS_TEST_FIXTURE* aFixture ) :
            MOCK_PNS_KICAD_IFACE( aFixture )
    {
        SetBoard( &m_twoLayerBoard );
    }

    void SyncWorld( PNS::NODE* aWorld ) override
    {
        aWorld->SetMaxClearance( 10000000 );
        aWorld->SetRuleResolver( GetRuleResolver() );

        auto track = std::make_unique<PNS::SEGMENT>( SEG( VECTOR2I( TRACK_X, -5000000 ), VECTOR2I( TRACK_X, 5000000 ) ),
                                                     (PNS::NET_HANDLE) 2 );
        track->SetWidth( TRACK_WIDTH );
        track->SetLayers( PNS_LAYER_RANGE( BOTTOM ) );
        aWorld->Add( std::move( track ) );

        aWorld->Add( std::make_unique<PNS::VIA>( VECTOR2I( VIA_X, 0 ), PNS_LAYER_RANGE( TOP, BOTTOM ), VIA_DIAMETER,
                                                 VIA_DRILL, (PNS::NET_HANDLE) 3 ) );
    }

private:
    BOARD m_twoLayerBoard;
};


// Copper and hole clearances to test with; which of the two decides how close a via can get
// depends on the pair.
struct VIA_CLEARANCES
{
    int copper;
    int holeToCopper;
    int holeToHole;

    int TrackDistance() const
    {
        using N = VIA_NEIGHBOURS_IFACE;
        return N::TRACK_WIDTH / 2 + std::max( N::VIA_DIAMETER / 2 + copper, N::VIA_DRILL / 2 + holeToCopper );
    }

    int ViaDistance() const
    {
        using N = VIA_NEIGHBOURS_IFACE;
        return std::max( { N::VIA_DIAMETER + copper, N::VIA_DIAMETER / 2 + N::VIA_DRILL / 2 + holeToCopper,
                           N::VIA_DRILL + holeToHole } );
    }
};

const std::vector<VIA_CLEARANCES> viaClearances = { { 200000, 200000, 200000 },     // copper decides
                                                    { 90000, 200000, 200000 },      // hole to copper
                                                    { 90000, 200000, 450000 } };    // and hole to hole
} // namespace


// A via dragged in walkaround mode to where it's too close to something has to slide along it, also
// when it's only the hole that is too close, instead of staying behind.
BOOST_FIXTURE_TEST_CASE( PNSDragViaSlidesAtHoleClearance, PNS_TEST_FIXTURE )
{
    using NEIGHBOURS = VIA_NEIGHBOURS_IFACE;

    for( const VIA_CLEARANCES& cl : viaClearances )
    {
        BOOST_TEST_CONTEXT( "clearances " << cl.copper << " " << cl.holeToCopper << " " << cl.holeToHole )
        {
            VIA_NEIGHBOURS_IFACE  iface( this );
            PNS::ROUTING_SETTINGS settings( nullptr, "" );

            settings.SetMode( PNS::RM_Walkaround );
            m_router->SetInterface( &iface );
            m_router->LoadSettings( &settings );

            m_ruleResolver.m_defaultClearance = cl.copper;
            m_ruleResolver.m_defaultHole2Copper = cl.holeToCopper;
            m_ruleResolver.m_defaultHole2Hole = cl.holeToHole;

            std::unique_ptr<PNS::NODE> world( new PNS::NODE );
            iface.SyncWorld( world.get() );

            PNS::VIA* via = new PNS::VIA( VECTOR2I( 0, 0 ), PNS_LAYER_RANGE( NEIGHBOURS::TOP, NEIGHBOURS::BOTTOM ),
                                          NEIGHBOURS::VIA_DIAMETER, NEIGHBOURS::VIA_DRILL,
                                          (PNS::NET_HANDLE) 1 );
            world->AddRaw( via );

            PNS::ITEM_SET items;
            items.Add( via );

            PNS::DRAGGER dragger( m_router );
            dragger.SetWorld( world.get() );
            dragger.SetMode( PNS::DM_VIA );

            BOOST_REQUIRE( dragger.Start( VECTOR2I( 0, 0 ), items ) );
            BOOST_REQUIRE( dragger.Drag( VECTOR2I( 0, 0 ) ) );

            auto dragTo = [&]( const VECTOR2I& aCursor )
            {
                BOOST_CHECK( dragger.Drag( aCursor ) );

                std::set<PNS::ITEM*> netItems;
                dragger.CurrentNode()->AllItemsInNet( (PNS::NET_HANDLE) 1, netItems );

                // The hole of the via is in there too
                auto it = std::find_if( netItems.begin(), netItems.end(),
                                        []( const PNS::ITEM* aItem )
                                        {
                                            return aItem->OfKind( PNS::ITEM::VIA_T );
                                        } );

                BOOST_REQUIRE( it != netItems.end() );
                return ( *it )->Anchor( 0 );
            };

            // Along the track, from where the via just fits to well into the clearance area
            const int trackLimit = NEIGHBOURS::TRACK_X - cl.TrackDistance();

            for( int over = 0; over <= 250000; over += 10000 )
            {
                BOOST_TEST_CONTEXT( "cursor " << over << " too close to the track" )
                {
                    const int y = 500000 + over;
                    VECTOR2I  pos = dragTo( VECTOR2I( trackLimit + over, y ) );

                    BOOST_CHECK_LE( std::abs( pos.x - trackLimit ), 10 );
                    BOOST_CHECK_LE( std::abs( pos.y - y ), 10 );
                }
            }

            // Towards the other via
            const int viaLimit = NEIGHBOURS::VIA_X + cl.ViaDistance();

            for( int over = 0; over <= 300000; over += 10000 )
            {
                BOOST_TEST_CONTEXT( "cursor " << over << " too close to the via" )
                {
                    VECTOR2I pos = dragTo( VECTOR2I( viaLimit - over, 0 ) );

                    BOOST_CHECK_LE( std::abs( pos.x - viaLimit ), 10 );
                    BOOST_CHECK_LE( std::abs( pos.y ), 10 );
                }
            }

            world->KillChildren();
            m_router->SetInterface( m_iface );
        }
    }
}


// The same for a via placed at the end of the track being routed
BOOST_FIXTURE_TEST_CASE( PNSPlaceViaAtHoleClearance, PNS_TEST_FIXTURE )
{
    using NEIGHBOURS = VIA_NEIGHBOURS_IFACE;

    for( const VIA_CLEARANCES& cl : viaClearances )
    {
        BOOST_TEST_CONTEXT( "clearances " << cl.copper << " " << cl.holeToCopper << " " << cl.holeToHole )
        {
            VIA_NEIGHBOURS_IFACE  iface( this );
            PNS::ROUTING_SETTINGS settings( nullptr, "" );
            PNS::SIZES_SETTINGS   sizes;

            settings.SetMode( PNS::RM_Walkaround );
            m_router->SetInterface( &iface );
            m_router->LoadSettings( &settings );
            m_router->SetMode( PNS::PNS_MODE_ROUTE_SINGLE );

            sizes.SetTrackWidth( NEIGHBOURS::TRACK_WIDTH );
            sizes.SetBoardMinTrackWidth( NEIGHBOURS::TRACK_WIDTH );
            sizes.SetViaDiameter( NEIGHBOURS::VIA_DIAMETER );
            sizes.SetViaDrill( NEIGHBOURS::VIA_DRILL );
            m_router->UpdateSizes( sizes );

            m_ruleResolver.m_defaultClearance = cl.copper;
            m_ruleResolver.m_defaultHole2Copper = cl.holeToCopper;
            m_ruleResolver.m_defaultHole2Hole = cl.holeToHole;
            m_router->SyncWorld();

            BOOST_REQUIRE( m_router->StartRouting( VECTOR2I( 0, -2000000 ), nullptr, NEIGHBOURS::TOP ) );
            m_router->ToggleViaPlacement();

            const int trackLimit = NEIGHBOURS::TRACK_X - cl.TrackDistance();

            for( int over = 0; over <= 250000; over += 10000 )
            {
                BOOST_TEST_CONTEXT( "cursor " << over << " too close to the track" )
                {
                    const VECTOR2I cursor( trackLimit + over, 500000 + over );
                    BOOST_CHECK( m_router->Move( cursor, nullptr ) );

                    const PNS::LINE trace = static_cast<PNS::LINE_PLACER*>( m_router->Placer() )->Trace();
                    BOOST_REQUIRE( trace.EndsWithVia() );

                    BOOST_CHECK_LE( std::abs( trace.Via().Pos().x - trackLimit ), 10 );
                    BOOST_CHECK_LE( std::abs( trace.Via().Pos().y - cursor.y ), 10 );
                }
            }

            m_router->StopRouting();
            m_router->SetInterface( m_iface );
        }
    }
}
