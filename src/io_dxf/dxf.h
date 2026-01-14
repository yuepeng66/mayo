// dxf.h
// Copyright (c) 2009, Dan Heeks
// This program is released under the BSD license. See the file COPYING for details.
// modified 2018 wandererfan

// MAYO: file taken from FreeCad/src/Mod/Import/App/dxf.h -- commit #55292e9

#pragma once

#include <cmath>
#include <cstdio>
#include <cstring>
#include <functional>
#include <fstream>
#include <iosfwd>
#include <list>
#include <unordered_map>
#include <unordered_set>
#include <string>
#include <string_view>
#include <vector>

#include "freecad.h"

#include "../base/math_const.h"
#include "../base/span.h"

typedef enum
{
    eUnspecified = 0,   // Unspecified (No units)
    eInches,
    eFeet,
    eMiles,
    eMillimeters,
    eCentimeters,
    eMeters,
    eKilometers,
    eMicroinches,
    eMils,
    eYards,
    eAngstroms,
    eNanometers,
    eMicrons,
    eDecimeters,
    eDekameters,
    eHectometers,
    eGigameters,
    eAstronomicalUnits,
    eLightYears,
    eParsecs
} eDxfUnits_t;

struct DxfCoords {
    double x;
    double y;
    double z;
};

struct DxfScale {
    double x;
    double y;
    double z;
};

using DxfStringRef = std::string_view;
using DxfColorIndex = int;
constexpr DxfColorIndex dxfColorByLayer = 256;
constexpr DxfColorIndex dxfColorByBlock = 0;

struct Dxf_STYLE {
    // Code: 2
    DxfStringRef name;
    // Code: 40
    double fixedTextHeight = 0;
    // Code: 41
    double widthFactor = 1.;
    // Code: 50
    // AutoCad documentation doesn't specify units, but "Group Codes in Numerical Order" section
    // states that codes 50-58 are in degrees
    double obliqueAngle = 0.;
    // Code: 3
    DxfStringRef primaryFontFileName;
    // Code: 4
    DxfStringRef bigFontFileName;

    // TODO Code 70(standard flag values)
    // TODO Code 71(text generation flags)
    // TODO Code 42(last height used)
};

struct Dxf_LAYER {
    // Code: 2
    DxfStringRef name;
    // Code: 6
    DxfStringRef lineTypeName;
    // Code: 62
    DxfColorIndex colorId = dxfColorByLayer;
    // Code: 70
    unsigned flags = 0;
};

// Common group codes for entities
struct Dxf_BaseEntity {
    enum class Type {
        Unknown = 0,
        Block,
        Text, MText, Line, LwPolyline, Polyline, Insert, Face3D, Solid, Spline, Arc, Circle, Ellipse, Point
    };
    Type type = Type::Unknown;
    // Code: 6
    DxfStringRef lineTypeName;
    // Code: 8
    DxfStringRef layerName;
    // Code: 60
    bool isVisible = true;
    // Code: 62
    DxfColorIndex colorId = dxfColorByLayer;
    // Code: 67
    enum class Space { Model = 0, Paper = 1 };
    Space space = Space::Model;
};

struct Dxf_BaseGeom2dEntity : public Dxf_BaseEntity {
    // Code: 39
    double thickness = 0.;
    // Code: 210, 220, 230
    DxfCoords extrusionDirection = {0., 0., 1.};
};

struct Dxf_POINT : public Dxf_BaseGeom2dEntity {
    // Code: 10, 20, 30
    DxfCoords location;
    // Code: 50
    double angleXAxis = 0.; // degrees
};

struct Dxf_TEXT : public Dxf_BaseGeom2dEntity {
    // Code: 10, 20, 30
    DxfCoords firstAlignmentPoint = {};
    // Code: 40
    double height = 0.;
    // Code: 1
    DxfStringRef str;
    // Code: 50
    // AutoCad documentation doesn't specify units, but "Group Codes in Numerical Order" section
    // states that codes 50-58 are in degrees
    double rotationAngle = 0.; // degress
    // Code: 41
    // "This value is also adjusted when fit-type text is used"
    double relativeXScaleFactorWidth = 1.;
    // Code: 51
    // AutoCad documentation doesn't specify units, but "Group Codes in Numerical Order" section
    // states that codes 50-58 are in degrees
    double obliqueAngle = 0.; // degrees
    // Code: 7  text style name(default=STANDARD)
    DxfStringRef styleName;
    // Code: 71  (0: default, 2: backward(mirrored in X), 4: upside down(mirrored in Y)
    unsigned generationFlags = 0;

    // Code: 72
    enum class HorizontalJustification {
        Left = 0, Center = 1, Right = 2, Aligned = 3, Middle = 4, Fit = 5
    };
    HorizontalJustification horizontalJustification = HorizontalJustification::Left;
    // Code: 11, 21, 31
    DxfCoords secondAlignmentPoint = {};

    enum class VerticalJustification {
        Baseline = 0, Bottom = 1, Middle = 2, Top = 3
    };
    // Code: 73
    VerticalJustification verticalJustification = VerticalJustification::Baseline;
};

struct Dxf_MTEXT : public Dxf_BaseGeom2dEntity {
    enum class AttachmentPoint {
        TopLeft = 1, TopCenter,    TopRight,
        MiddleLeft,  MiddleCenter, MiddleRight,
        BottomLeft,  BottomCenter, BottomRight
    };

    // Code: 10, 20, 30
    DxfCoords insertionPoint = {};
    // Code: 40
    double height = 0.;
    // Code: 41
    double referenceRectangleWidth = 0;
    // Code 71
    AttachmentPoint attachmentPoint = AttachmentPoint::TopLeft;

    // TODO Code 72(drawing direction)

    // Code: 1, 3
    DxfStringRef str;

    // TODO Code 7(text sytle name)

    // Code: 11, 21, 31
    DxfCoords xAxisDirection = {1., 0., 0.}; // WCS

    // NOTE AutoCad documentation states that codes 42, 43 are "read-only, ignored if supplied"

    double rotationAngle = 0.; // radians(AutoCad documentation)

    // TODO Code 73(line spacing style)
    // TODO Code 44(line spacing factor)
    // TODO Code 90(background fill setting)
    // TODO Code 420-429(background color, if RGB)
    // TODO Code 430-439(background color, if name)
    // TODO Code 45(fill box scale)
    // TODO Code 63(background fill color)
    // TODO Code 441(transparency of background fill color)
    // TODO Codes for columns: 75, 76, 78, 79, 48, 49, 50

    enum class ColumnType { None = 0, Static, Dynamic };
    bool acadHasColumnInfo = false;
    ColumnType acadColumnInfo_Type = ColumnType::None;
    bool acadColumnInfo_AutoHeight = false;
    int acadColumnInfo_Count = 0;
    bool acadColumnInfo_FlowReversed = false;
    double acadColumnInfo_Width = 0.;
    double acadColumnInfo_GutterWidth = 0.;

    bool acadHasDefinedHeight = false;
    double acadDefinedHeight = 0.;
};

struct Dxf_LINE : public Dxf_BaseGeom2dEntity {
    // Code: 10, 20, 30
    DxfCoords startPoint = {};
    // Code: 11, 21, 31
    DxfCoords endPoint = {};
};

struct Dxf_POLYLINE : public Dxf_BaseGeom2dEntity {
    struct Vertex {
        enum class Bulge { StraightSegment = 0, SemiCircle = 1 };
        enum Flag {
            None = 0,
            ExtraVertex = 1,
            CurveFitTangent = 2,
            NotUsed = 4,
            SplineVertex = 8,
            SplineFrameControlPoint = 16,
            Polyline3dVertex = 32,
            Polygon3dVertex = 64,
            PolyfaceMeshVertex = 128
        };
        using Flags = unsigned;

        // Code: 10, 20, 30
        DxfCoords point = {};
        // Code: 40
        double startingWidth = 0.;
        // Code: 41
        double endingWidth = 0.;
        // Code: 42
        Bulge bulge = Bulge::StraightSegment;
        // Code: 70
        Flags flags = Flag::None;
        // Code: 50
        double curveFitTangentDirection = 0.;
        // Code: 71
        int polyfaceMeshVertex1 = 0;
        // Code: 72
        int polyfaceMeshVertex2 = 0;
        // Code: 73
        int polyfaceMeshVertex3 = 0;
        // Code: 74
        int polyfaceMeshVertex4 = 0;
        // Code: 91
        // int identifier = 0;
    };

    enum Flag {
        None = 0,
        Closed = 1,
        CurveFit = 2,
        SplineFit = 4,
        Polyline3d = 8,
        PolygonMesh3d = 16,
        PolygonMeshClosedNDir = 32,
        PolyfaceMesh = 64,
        ContinuousLinetypePattern = 128
    };
    using Flags = unsigned;

    enum PolylineType {
        NoSmoothSurfaceFitted = 0,
        QuadraticBSplineSurface = 5,
        CubicBSplineSurface = 6,
        BezierSurface = 8
    };

    // Code: 70
    Flags flags = Flag::None;
    // Code: 40
    double defaultStartWidth = 0.;
    // Code: 41
    double defaultEndWidth = 0.;
    // Code: 71(number of vertices in the mesh)
    int polygonMeshMVertexCount = 0;
    // Code: 72(number of faces in the mesh)
    int polygonMeshNVertexCount = 0;
    // Code: 73
    double smoothSurfaceMDensity = 0.;
    // Code: 74
    double smoothSurfaceNDensity = 0.;
    // Code: 75
    PolylineType polylineType = PolylineType::NoSmoothSurfaceFitted;

    std::vector<Vertex> vertices;
};

struct Dxf_LWPOLYLINE : public Dxf_BaseGeom2dEntity {
    struct Vertex {
        // Code: 10
        double x = 0;
        // Code: 20
        double y = 0;
        // Code: 40
        double startWidth = 0.;
        // Code: 41
        double endWidth = 0.;
        // Code: 42
        double bulge = 0.;
    };

    // Code: 38
    double elevation = 0.;
    // Code: 43
    double constantWidth = 0.;
    // Code: 70 (1: Closed, 128: Plinegen)
    unsigned flag = 0;

    std::vector<Vertex> vertices;
};

struct Dxf_BLOCK : public Dxf_BaseEntity {
    // Code: 2 or 3
    DxfStringRef name;
    // Code: 10, 20, 30
    DxfCoords basePoint = {};

    std::vector<const Dxf_BaseEntity*> entities;
};

struct Dxf_INSERT : public Dxf_BaseEntity {
    // Code: 2
    DxfStringRef blockName;
    // Code: 10, 20, 30
    DxfCoords insertPoint = {}; // OCS
    // Code: 41, 42, 43
    DxfScale scaleFactor = { 1., 1., 1. };
    // Code: 50
    double rotationAngle = 0.; // degrees
    // Code: 70
    int columnCount = 1;
    // Code: 71
    int rowCount = 1;
    // Code: 44
    double columnSpacing = 0.;
    // Code: 45
    double rowSpacing = 0.;
    // Code: 210, 220, 230
    DxfCoords extrusionDirection = { 0., 0., 1. };
};

struct Dxf_QuadBase {
    // Code: 10, 20, 30
    DxfCoords corner1;
    // Code: 11, 21, 31
    DxfCoords corner2;
    // Code: 12, 22, 32
    DxfCoords corner3;
    // Code: 13, 23, 33
    DxfCoords corner4;
    bool hasCorner4 = false;
};

struct Dxf_3DFACE : public Dxf_BaseEntity, public Dxf_QuadBase {
    enum Flag {
        None = 0,
        InvisibleEdge1 = 1,
        InvisibleEdge2 = 2,
        InvisibleEdge3 = 4,
        InvisibleEdge4 = 8
    };
    using Flags = unsigned;

    // Code: 70
    Flags flags = Flag::None;
};

struct Dxf_SOLID : public Dxf_BaseGeom2dEntity, public Dxf_QuadBase {
};

struct Dxf_SPLINE : public Dxf_BaseEntity {
    enum Flag {
        None = 0,
        Closed = 1,
        Periodic = 2,
        Rational = 4,
        Planar = 8,
        Linear = 16 // Planar bit is also set
    };
    using Flags = unsigned;

    // Code: 210, 220, 230
    DxfCoords normalVector = { 0., 0., 1. };
    // Code: 70
    Flags flags = Flag::None;
    // Code: 71
    int degree = 0;

    // Code: 42
    double knotTolerance = 0.0000001;
    // Code: 43
    double controlPointTolerance = 0.0000001;
    // Code: 44
    double fitTolerance = 0.0000000001;

    // Code: 12, 22, 32
    std::vector<DxfCoords> startTangents;
    // Code: 13, 23, 33
    std::vector<DxfCoords> endTangents;
    // Code: 40
    std::vector<double> knots;
    // Code: 41
    std::vector<double> weights;
    // Code: 10, 20, 30
    std::vector<DxfCoords> controlPoints;
    // Code: 11, 21, 31
    std::vector<DxfCoords> fitPoints;
};

struct Dxf_ARC : public Dxf_BaseGeom2dEntity {
    // Code: 10, 20, 30
    DxfCoords centerPoint = {};
    // Code: 40
    double radius = 0.;
    // Code: 50
    double startAngle = 0; // degrees
    // Code: 51
    double endAngle = 0; // degrees
};

struct Dxf_CIRCLE : public Dxf_BaseGeom2dEntity {
    // Code: 10, 20, 30
    DxfCoords centerPoint = {};
    // Code: 40
    double radius = 0.;
};

struct Dxf_ELLIPSE : public Dxf_BaseGeom2dEntity {
    // Code: 10, 20, 30
    DxfCoords centerPoint = {};
    // Code: 11, 21, 31
    DxfCoords majorAxisEndPoint = {};
    // Code: 40
    double ratioMinorMajorAxis = 0.;
    // Code: 41
    double startParam = 0.;
    // Code: 42
    double endParam = 2 * Mayo::MathConst::pi;
};

typedef enum
{
    RUnknown,
    ROlder,
    R10,
    R11_12,
    R13,
    R14,
    R2000,
    R2004,
    R2007,
    R2010,
    R2013,
    R2018,
    RNewer,
} eDXFVersion_t;

namespace DxfPrivate {

enum class StringToErrorMode { Throw = 0x1, ReturnErrorValue = 0x2 };

double stringToDouble(
    const std::string& line,
    StringToErrorMode errorMode = StringToErrorMode::Throw
);

int stringToInt(
    const std::string& line,
    StringToErrorMode errorMode = StringToErrorMode::Throw
);

unsigned stringToUnsigned(
    const std::string& line,
    StringToErrorMode errorMode = StringToErrorMode::Throw
);

} // namespace DxfPrivate

// derive a class from this and implement it's virtual functions
class CDxfRead
{
private:
    std::ifstream m_ifs;

    bool m_fail = false;
    std::string m_str;
    std::string m_unused_line;
    eDxfUnits_t m_eUnits = eMillimeters;
    bool m_measurement_inch = false;

    std::streamsize m_gcount = 0;

    bool ReadInsUnits();
    bool ReadMeasurement();
    bool ReadAcadVer();
    bool ReadDwgCodePage();

    bool ReadLayer();
    bool ReadStyle();
    bool ReadLine();
    bool ReadMText();
    bool ReadText();
    bool ReadArc();
    bool ReadCircle();
    bool ReadEllipse();
    bool ReadPoint();
    bool ReadSpline();
    bool ReadLwPolyLine();
    bool ReadPolyLine();
    bool ReadVertex(Dxf_POLYLINE::Vertex* vertex);
    bool Read3dFace();
    bool ReadSolid();
    bool ReadSection();
    bool ReadTable();
    bool ReadEndSec();

    bool ReadInsert();
    bool ReadDimension();
    bool ReadBlock();

    bool ResolveEncoding();

    template<unsigned XCode = 10, unsigned YCode = 20, unsigned ZCode = 30>
    void handleCoordCode(int n, DxfCoords* coords)
    {
        switch (n) {
        case XCode:
            coords->x = mm(DxfPrivate::stringToDouble(m_str));
            break;
        case YCode:
            coords->y = mm(DxfPrivate::stringToDouble(m_str));
            break;
        case ZCode:
            coords->z = mm(DxfPrivate::stringToDouble(m_str));
            break;
        }
    }

    template<unsigned XCode, unsigned YCode, unsigned ZCode>
    void HandleVectorCoordCode(int n, std::vector<DxfCoords>* ptrVecCoords)
    {
        if (n == XCode || ptrVecCoords->empty())
            ptrVecCoords->push_back({});

        handleCoordCode<XCode, YCode, ZCode>(n, &ptrVecCoords->back());
    }

    void handleCommonGroupCode(Dxf_BaseEntity* entity, int n);
    void handleCommonGroupCode(Dxf_BaseGeom2dEntity* entity, int n);

    void put_line(const std::string& value);

    void ReportError_readInteger(const char* context);

protected:
    eDXFVersion_t m_version = RUnknown;  // Version from $ACADVER variable in DXF

    std::streamsize gcount() const;
    virtual void get_line();
    virtual void ReportError(const std::string& /*msg*/) {}

    virtual bool setSourceEncoding(const std::string& /*codepage*/) { return true; }
    virtual std::string toUtf8(const std::string& strSource) { return strSource; }

public:
    CDxfRead(const char* filepath); // this opens the file
    virtual ~CDxfRead(); // this closes the file

    bool failed() const { return m_fail; }

    double mm(double value) const;

    const Dxf_BLOCK* findBlock(DxfStringRef name) const;
    const Dxf_STYLE* findStyle(DxfStringRef name) const;

    void read();
    Mayo::Span<const Dxf_BaseEntity* const> allEntities() const { return m_entities; }

private:
    bool readEntity(
        const std::function<void()>& fnEntityHandler,
        const std::function<void(int)>& fnCodeHandler,
        std::string_view entityTypeName
    );

    template<typename ENTITY_VALUE, typename ENTITY>
    void addEntity(ENTITY&& entity, std::vector<ENTITY_VALUE>& entityStore)
    {
        static_assert(std::is_constructible_v<ENTITY_VALUE, ENTITY&&>);
        entityStore.push_back(std::forward<ENTITY>(entity));
        if (m_currentBlock)
            m_currentBlock->entities.push_back(&entityStore.back());
        else
            m_entities.push_back(&entityStore.back());
    }

    DxfStringRef cacheString(const std::string& str, bool* cacheHit = nullptr);
    std::list<std::string> m_stringPools;
    std::unordered_set<std::string_view> m_stringCache;

    // Code Page name from $DWGCODEPAGE or null if none/not read yet
    std::string m_CodePage;

    std::vector<Dxf_POINT> m_points;
    std::vector<Dxf_ARC> m_arcs;
    std::vector<Dxf_CIRCLE> m_circles;
    std::vector<Dxf_ELLIPSE> m_ellipses;
    std::vector<Dxf_TEXT> m_texts;
    std::vector<Dxf_MTEXT> m_mtexts;
    std::vector<Dxf_LINE> m_lines;
    std::vector<Dxf_LWPOLYLINE> m_lwpolylines;
    std::vector<Dxf_POLYLINE> m_polylines;
    std::vector<Dxf_INSERT> m_inserts;
    std::vector<Dxf_3DFACE> m_3dfaces;
    std::vector<Dxf_SOLID> m_solids;
    std::vector<Dxf_SPLINE> m_splines;
    std::vector<Dxf_BLOCK> m_blocks;
    std::vector<Dxf_STYLE> m_styles;
    std::vector<Dxf_LAYER> m_layers;
    std::vector<const Dxf_BaseEntity*> m_entities;
    Dxf_BLOCK* m_currentBlock = nullptr;

    std::unordered_map<std::string, std::function<bool()>> m_mapEntityHandler;
    std::unordered_map<DxfStringRef, const Dxf_BLOCK*> m_mapBlock;
    std::unordered_map<DxfStringRef, const Dxf_STYLE*> m_mapStyle;
    std::unordered_map<DxfStringRef, const Dxf_LAYER*> m_mapLayer;
};
