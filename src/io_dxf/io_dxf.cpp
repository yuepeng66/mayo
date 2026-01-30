/****************************************************************************
** Copyright (c) 2021, Fougue Ltd. <http://www.fougue.pro>
** All rights reserved.
** See license at https://github.com/fougue/mayo/blob/master/LICENSE.txt
****************************************************************************/

#include "io_dxf.h"

#include "../base/brep_utils.h"
#include "../base/cpp_utils.h"
#include "../base/document.h"
#include "../base/filepath.h"
#include "../base/geom_utils.h"
#include "../base/math_utils.h"
#include "../base/mesh_utils.h"
#include "../base/messenger.h"
#include "../base/occ_handle.h"
#include "../base/property_builtins.h"
#include "../base/property_enumeration.h"
#include "../base/task_progress.h"
#include "../base/string_conv.h"
#include "../base/tkernel_utils.h"
#include "../base/unit_system.h"
#include "aci_table.h"
#include "dxf.h"

#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakeVertex.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepBuilderAPI_GTransform.hxx>
#include <BRepPrimAPI_MakePrism.hxx>
#include <BRep_Builder.hxx>
#include <BSplCLib.hxx>
#include <Font_BRepTextBuilder.hxx>
#include <Font_FontMgr.hxx>
#include <GeomAPI_Interpolate.hxx>
#include <Geom_BSplineCurve.hxx>
#include <Geom_TrimmedCurve.hxx>
#include <Graphic3d_HorizontalTextAlignment.hxx>
#include <Graphic3d_VerticalTextAlignment.hxx>
#include <GC_MakeArcOfCircle.hxx>
#include <Poly_Triangulation.hxx>
#include <Precision.hxx>
#include <Resource_Unicode.hxx>
#include <TDataStd_Name.hxx>
#include <TopoDS_Edge.hxx>
#include <XCAFDoc_ShapeTool.hxx>
#include <gp_Circ.hxx>
#include <gp_Elips.hxx>
#include <gp_Trsf.hxx>

#include <fmt/format.h>
#include <algorithm>
#include <functional>
#include <iostream>
#include <optional>
#include <sstream>
#include <string_view>

#include <variant>

#define MAYO_IO_DXF_DEBUG_TRACE 1

namespace Mayo::IO {

namespace {

bool startsWith(std::string_view str, std::string_view prefix)
{
    return str.substr(0, prefix.size()) == prefix;
}

std::string toLowerCase_C(const std::string& str)
{
    std::string lstr = str;
    for (char& c : lstr)
        c = std::tolower(c, std::locale::classic());

    return lstr;
}

const Enumeration& systemFontNames()
{
    static Enumeration fontNames;
    static TColStd_SequenceOfHAsciiString seqFontName;
    if (fontNames.empty()) {
        OccHandle<Font_FontMgr> fontMgr = Font_FontMgr::GetInstance();
        fontMgr->GetAvailableFontsNames(seqFontName);
        int i = 0;
        for (const OccHandle<TCollection_HAsciiString>& fontName : seqFontName)
            fontNames.addItem(i++, { {}, to_stdStringView(fontName->String()) });
    }

    return fontNames;
}

gp_Pnt toOccPnt(const DxfCoords& coords)
{
    return { coords.x, coords.y, coords.z };
}

gp_Vec toOccVec(const DxfCoords& coords)
{
    return { coords.x, coords.y, coords.z };
}

gp_Dir toOccDir(const DxfCoords& coords, const gp_Dir& defaultDir = gp::DZ())
{
    if (!std::isfinite(coords.x) || !std::isfinite(coords.y) || !std::isfinite(coords.z))
        return defaultDir;

    const gp_Vec v = toOccVec(coords);
    if (v.SquareMagnitude() <= Precision::SquareConfusion())
        return defaultDir;

    return v;
}

struct Frame {
    gp_Dir u;
    gp_Dir v;
    gp_Dir w;
};

struct Placement {
    gp_Ax2 ax2;
    Frame frame;
};

Frame makeOcsFrame(const gp_Dir& w)
{
    // Fallback vector(numerically robust: (≈cos 45°))
    gp_Dir a = (std::abs(w.Z()) < 0.7071067811865476) ? gp::DZ() : gp::DX();
    gp_Vec uvec = gp_Vec{a} ^ gp_Vec{w}; // a × w
    if (uvec.SquareMagnitude() <= Precision::SquareConfusion()) {
        a = gp::DY();
        uvec = gp_Vec{a} ^ gp_Vec{w};
    }

    const gp_Dir u{uvec};
    const gp_Dir v{gp_Vec{w} ^ gp_Vec{u}}; // right-handed: v = w × u
    return {u, v, w};
}


Placement makePlacementFromOcs(
        const DxfCoords& centerOcs, const DxfCoords& extrusionDir, const gp_Pnt& originWcs = gp::Origin()
    )
{
    Placement pl;
    pl.frame = makeOcsFrame(toOccDir(extrusionDir));
    // Mapping OCS -> WCS
    const gp_Pnt cw = originWcs.Translated(
        gp_Vec{pl.frame.u} * centerOcs.x
        + gp_Vec{pl.frame.v} * centerOcs.y
        + gp_Vec{pl.frame.w} * centerOcs.z
    );
    // Z=w, X=u → déterministic orientation
    pl.ax2 = gp_Ax2{cw, pl.frame.w, pl.frame.u};
    return pl;
}

// Normalize angle `a` in degrees within [0,360)
double normalizeAngleDeg(double a)
{
    double r = std::fmod(a, 360.0);
    if (r < 0.0)
        r += 360.0;

    return r;
}

// Point on circle from OCS angle(radians)
// P(θ) = C + R*(cosθ * u + sinθ * v)
gp_Pnt pointOnCircle(const gp_Pnt& C, double R, double theta, const gp_Dir& u, const gp_Dir& v)
{
    return C.Translated(gp_Vec{u} * (R * std::cos(theta)) + gp_Vec{v} * (R * std::sin(theta)));
}

TopoDS_Shape makeExtrusionShape(const TopoDS_Shape& shape, double thickness, const gp_Dir& extrusionDir)
{
    if (std::abs(thickness) > Precision::Confusion()) {
        const gp_Vec h = gp_Vec{extrusionDir} * thickness;
        return BRepPrimAPI_MakePrism(shape, h).Shape();
    }
    else {
        return shape;
    }
}

// Tests if `scale' is uniform(isotropic)
bool isUniformScale(const DxfScale& scale)
{
    return MathUtils::fuzzyEqual(scale.x, scale.y) && MathUtils::fuzzyEqual(scale.y, scale.z);
}

// Is `scale` a unit-like triple{±1, ±1, ±1}?
bool isUnitScale(const DxfScale& scale)
{
    return MathUtils::fuzzyEqual(std::abs(scale.x), 1.)
           && MathUtils::fuzzyEqual(std::abs(scale.y), 1)
           && MathUtils::fuzzyEqual(std::abs(scale.z), 1)
        ;
}

gp_Trsf unitScaleTrsf(const gp_Pnt& pnt, const Frame& frame, const DxfScale& scale)
{
    gp_Trsf trsf;
    assert(isUnitScale(scale));

    const double sx = scale.x;
    const double sy = scale.y;
    const double sz = scale.z;
    const int negativeCount = (sx < .0 ? 1 : 0) + (sy < 0. ? 1 : 0) + (sz < 0. ? 1 : 0);
    if (negativeCount == 0) {
    }
    else if (negativeCount == 1) {
        // Mirror normal to the corresponding axis
        const gp_Dir n = (sx < 0) ? frame.u : (sy < 0) ? frame.v : frame.w;
        trsf.SetMirror(gp_Ax2(pnt, n));   // plane passing through `pnt` which normal `n`
    }
    else if (negativeCount == 2) {
        // Rotate by 180° around axis corresponding to positive sign
        const gp_Dir axis = (sx > 0) ? frame.u : (sy > 0) ? frame.v : frame.w;
        trsf.SetRotation(gp_Ax1(pnt, axis), MathConst::pi);
    }
    else {
        // Central symmetry
        trsf.SetMirror(pnt);
    }

    return trsf;
}

// OCS point -> WCS(with ⟨u,v,w⟩ frame)
gp_Pnt ocsPointToWcs(const DxfCoords& pnt, const Frame& frame)
{
    return gp::Origin().Translated(
        gp_Vec{frame.u}*pnt.x + gp_Vec{frame.v}*pnt.y + gp_Vec{frame.w}*pnt.z
    );
}

// OCS vector -> WCS(with ⟨u,v,w⟩ frame)
gp_Vec ocsVecToWcs(const DxfCoords& vec, const Frame& frame)
{
    return gp_Vec{frame.u}*vec.x + gp_Vec{frame.v}*vec.y + gp_Vec{frame.w}*vec.z;
}

} // namespace

class DxfReader::Internal : public CDxfRead {
public:
    bool read(const FilePath& filepath, TaskProgress* progress = nullptr);

    void setTargetDocument(const DocumentPtr& doc) { m_targetDoc = doc; }
    void setMessenger(Messenger* messenger) { m_messenger = messenger; }
    void setParameters(const DxfReader::Parameters& params) { m_params = params; }

    void ReportError(const std::string& msg) override;

    TopoDS_Shape createEntityShape(const Dxf_EntityVariant& entityVar);
    TopoDS_Shape createBlockShape(const Dxf_BLOCK& block);

    TopoDS_Shape createShape(const Dxf_3DFACE& face);
    TopoDS_Shape createShape(const Dxf_ARC& arc);
    TopoDS_Shape createShape(const Dxf_CIRCLE& circle);
    TopoDS_Shape createShape(const Dxf_ELLIPSE& ellipse);
    TopoDS_Shape createShape(const Dxf_INSERT& insert);
    TopoDS_Shape createShape(const Dxf_LINE& line);
    TopoDS_Shape createShape(const Dxf_LWPOLYLINE& polyline);
    TopoDS_Shape createShape(const Dxf_MTEXT& mtext);
    TopoDS_Shape createShape(const Dxf_POINT& point);
    TopoDS_Shape createShape(const Dxf_POLYLINE& polyline);
    TopoDS_Shape createShape(const Dxf_SOLID& solid);
    TopoDS_Shape createShape(const Dxf_SPLINE& spline);
    TopoDS_Shape createShape(const Dxf_TEXT& text);

    static OccHandle<Geom_BSplineCurve> createSplineFromPolesAndKnots(const Dxf_SPLINE& spline);
    static OccHandle<Geom_BSplineCurve> createInterpolationSpline(const Dxf_SPLINE& spline);

    gp_Pnt toPnt(const DxfCoords& coords) const;
    void addShape(const TopoDS_Shape& shape, const Dxf_BaseEntity& srcEntity);

    static TopoDS_Face makeFace(const Dxf_QuadBase& quad);

protected:
    void getLine() override;
    bool setSourceEncoding(const std::string& codepage) override;
    std::string toUtf8(const std::string& strSource) override;

private:
    enum class BlockState {
        Unvisited, Visiting, Resolved
    };
    struct OccBlock {
        BlockState state = BlockState::Unvisited;
        TopoDS_Shape shape;
    };

    DocumentPtr m_targetDoc;
    Messenger* m_messenger = nullptr;
    DxfReader::Parameters m_params;
    TaskProgress* m_progress = nullptr;
    std::uintmax_t m_fileSize = 0;
    std::uintmax_t m_fileReadSize = 0;
    Resource_FormatType m_srcEncoding = Resource_ANSI;
    std::unordered_map<DxfStringRef, OccBlock> m_mapOccBlock;
};

class DxfReader::Properties : public PropertyGroup {
    MAYO_DECLARE_TEXT_ID_FUNCTIONS(Mayo::IO::DxfReader::Properties)
public:
    Properties(PropertyGroup* parentGroup)
        : PropertyGroup(parentGroup)
    {
        this->scaling.setDescription(
                    textIdTr("Scale entities according some factor"));
        this->importAnnotations.setDescription(
                    textIdTr("Import text/dimension objects"));
        this->groupLayers.setDescription(
                    textIdTr("Group all objects within a layer into a single compound shape"));
        this->fontNameForTextObjects.setDescription(
                    textIdTr("Name of the font to be used when creating shape for text objects"));
    }

    void restoreDefaults() override {
        const DxfReader::Parameters params;
        this->scaling.setValue(params.scaling);
        this->importAnnotations.setValue(params.importAnnotations);
        this->groupLayers.setValue(params.groupLayers);
        this->fontNameForTextObjects.setValue(0);
    }

    PropertyDouble scaling{ this, textId("scaling") };
    PropertyBool importAnnotations{ this, textId("importAnnotations") };
    PropertyBool groupLayers{ this, textId("groupLayers") };
    PropertyEnumeration fontNameForTextObjects{ this, textId("fontNameForTextObjects"), &systemFontNames() };
};

DxfReader::~DxfReader()
{
    delete m_internal;
}

bool DxfReader::readFile(const FilePath& filepath, TaskProgress* progress)
{
    delete m_internal;
    m_internal = new DxfReader::Internal;
    m_internal->setParameters(m_params);
    m_internal->setMessenger(this->messenger() ? this->messenger() : &Messenger::null());
    return m_internal->read(filepath, progress);
}

TDF_LabelSequence DxfReader::transfer(DocumentPtr doc, TaskProgress* progress)
{
#if 0
    if (!m_internal)
        return {};

    m_internal->setTargetDocument(doc);
    TDF_LabelSequence seqLabel;
    OccHandle<XCAFDoc_ShapeTool> shapeTool = doc->xcaf().shapeTool();
    OccHandle<XCAFDoc_ColorTool> colorTool = doc->xcaf().colorTool();
    OccHandle<XCAFDoc_LayerTool> layerTool = doc->xcaf().layerTool();
    std::unordered_map<std::string, TDF_Label> mapLayerNameLabel;
    std::unordered_map<DxfColorIndex, TDF_Label> mapAciColorLabel;

    auto fnAddRootShape = [&](const TopoDS_Shape& shape, const std::string& shapeName, TDF_Label layer) {
        const TDF_Label labelShape = shapeTool->NewShape();
        shapeTool->SetShape(labelShape, shape);
        TDataStd_Name::Set(labelShape, to_OccExtString(shapeName));
        seqLabel.Append(labelShape);
        if (!layer.IsNull())
            layerTool->SetLayer(labelShape, layer, true/*onlyInOneLayer*/);

        return labelShape;
    };

    auto fnAddAci = [&](DxfColorIndex aci) -> TDF_Label {
        auto it = mapAciColorLabel.find(aci);
        if (it != mapAciColorLabel.cend())
            return it->second;

        if (0 <= aci && CppUtils::cmpLess(aci, std::size(aciTable))) {
            const RGB_Color& c = aciTable[aci].second;
            const TDF_Label colorLabel = colorTool->AddColor(
                Quantity_Color(c.r / 255., c.g / 255., c.b / 255., Quantity_TOC_RGB)
            );
            mapAciColorLabel.insert({ aci, colorLabel });
            return colorLabel;
        }

        return TDF_Label{};
    };

    for (const Dxf_EntityVariant& entityVar : m_internal->allEntities()) {
        const TopoDS_Shape entityShape = m_internal->createEntityShape(entityVar);
    }



    int iShape = 0;
    int shapeCount = 0;
    for (const auto& [layerName, vecEntity] : m_internal->layers()) {
        if (!startsWith(layerName, "BLOCKS")) {
            shapeCount = CppUtils::safeStaticCast<int>(shapeCount + vecEntity.size());
            const TDF_Label layerLabel = layerTool->AddLayer(to_OccExtString(layerName));
            mapLayerNameLabel.insert({ layerName, layerLabel });
        }
    }
    auto fnUpdateProgressValue = [&]{
        progress->setValue(MathUtils::toPercent(iShape, 0, shapeCount));
    };

    auto fnSetShapeColor = [=](const TDF_Label& labelShape, int aci) {
        const TDF_Label labelColor = fnAddAci(aci);
        if (!labelColor.IsNull())
            colorTool->SetColor(labelShape, labelColor, XCAFDoc_ColorGen);
    };

    if (!m_params.groupLayers) {
        for (const auto& [layerName, vecEntity] : m_internal->layers()) {
            if (startsWith(layerName, "BLOCKS"))
                continue; // Skip

            const TDF_Label layerLabel = CppUtils::findValue(layerName, mapLayerNameLabel);
            for (const DxfReader::Entity& entity : vecEntity) {
                const std::string shapeName = std::string("Shape_") + std::to_string(++iShape);
                const TDF_Label shapeLabel = fnAddRootShape(entity.shape, shapeName, layerLabel);
                colorTool->SetColor(shapeLabel, fnAddAci(entity.aci), XCAFDoc_ColorGen);
                fnUpdateProgressValue();
            }
        }
    }
    else {
        for (const auto& [layerName, vecEntity] : m_internal->layers()) {
            if (startsWith(layerName, "BLOCKS"))
                continue; // Skip

            TopoDS_Compound comp = BRepUtils::makeEmptyCompound();
            for (const Entity& entity : vecEntity) {
                if (!entity.shape.IsNull())
                    BRepUtils::addShape(&comp, entity.shape);
            }

            if (!comp.IsNull()) {
                const TDF_Label layerLabel = CppUtils::findValue(layerName, mapLayerNameLabel);
                const TDF_Label compLabel = fnAddRootShape(comp, layerName, layerLabel);
                // Check if all entities have the same color
                bool uniqueColor = true;
                const ColorIndex_t aci = !vecEntity.empty() ? vecEntity.front().aci : -1;
                for (const Entity& entity : vecEntity) {
                    uniqueColor = entity.aci == aci;
                    if (!uniqueColor)
                        break;
                }

                if (uniqueColor) {
                    fnSetShapeColor(compLabel, aci);
                }
                else {
                    for (const Entity& entity : vecEntity) {
                        if (!entity.shape.IsNull()) {
                            const TDF_Label entityLabel = shapeTool->AddSubShape(compLabel, entity.shape);
                            fnSetShapeColor(entityLabel, entity.aci);
                        }
                    }
                }
            }

            iShape = CppUtils::safeStaticCast<int>(iShape + vecEntity.size());
            fnUpdateProgressValue();
        }
    }

    return seqLabel;
#else
    return {};
#endif
}

std::unique_ptr<PropertyGroup> DxfReader::createProperties(PropertyGroup* parentGroup)
{
    return std::make_unique<Properties>(parentGroup);
}

void DxfReader::applyProperties(const PropertyGroup* group)
{
    auto ptr = dynamic_cast<const Properties*>(group);
    if (ptr) {
        m_params.scaling = ptr->scaling;
        m_params.importAnnotations = ptr->importAnnotations;
        m_params.groupLayers = ptr->groupLayers;
        m_params.fontNameForTextObjects = ptr->fontNameForTextObjects.valueName();
    }
}

bool DxfReader::Internal::read(const FilePath& filepath, TaskProgress* progress)
{
    std::ifstream fstr(filepath);
    if (!fstr.is_open())
        return false;

    m_fileSize = filepathFileSize(filepath);
    m_progress = progress;
    CDxfRead::read(fstr);
    return this->failed();
}

void DxfReader::Internal::getLine()
{
    CDxfRead::getLine();
    m_fileReadSize += this->gcount();
    if (m_progress)
        m_progress->setValue(MathUtils::toPercent(m_fileReadSize, 0, m_fileSize));
}

bool DxfReader::Internal::setSourceEncoding(const std::string& codepage)
{
    std::optional<Resource_FormatType> encoding;

#if OCC_VERSION_HEX >= OCC_VERSION_CHECK(7, 4, 0)
    if (codepage == "UTF8")
        encoding = Resource_FormatType_UTF8;
    else if (codepage == "ANSI_932") // Japanese
        encoding = Resource_FormatType_SJIS;
    else if (codepage == "ANSI_936") // UnifiedChinese
        encoding = Resource_FormatType_GB;
    else if (codepage == "ANSI_949") // Korean
        encoding = Resource_FormatType_EUC;
#endif

#if OCC_VERSION_HEX >= OCC_VERSION_CHECK(7, 5, 0)
    if (encoding)
        ; // Encoding already found above
    else if (codepage == "ANSI_936") // UnifiedChinese
        encoding = Resource_FormatType_GBK;
    else if (codepage == "ANSI_950") // TradChinese
        encoding = Resource_FormatType_Big5;
    else if (codepage == "ANSI_1250")
        encoding = Resource_FormatType_CP1250;
    else if (codepage == "ANSI_1251")
        encoding = Resource_FormatType_CP1251;
    else if (codepage == "ANSI_1252")
        encoding = Resource_FormatType_CP1252;
    else if (codepage == "ANSI_1253")
        encoding = Resource_FormatType_CP1253;
    else if (codepage == "ANSI_1254")
        encoding = Resource_FormatType_CP1254;
    else if (codepage == "ANSI_1255")
        encoding = Resource_FormatType_CP1255;
    else if (codepage == "ANSI_1256")
        encoding = Resource_FormatType_CP1256;
    else if (codepage == "ANSI_1257")
        encoding = Resource_FormatType_CP1257;
    else if (codepage == "ANSI_1258")
        encoding = Resource_FormatType_CP1258;
#endif

#if OCC_VERSION_HEX >= OCC_VERSION_CHECK(7, 6, 0)
    if (encoding)
        ; // Encoding already found above
    else if (codepage == "ANSI_850" || codepage == "DOS850")
        encoding = Resource_FormatType_CP850;
#endif

    if (encoding) {
        m_srcEncoding = encoding.value();
    }
    else {
        m_srcEncoding = Resource_ANSI;
        m_messenger->emitWarning("Codepage " + codepage + " not supported");
    }

    return true;
}

std::string DxfReader::Internal::toUtf8(const std::string& strSource)
{
    if (m_srcEncoding == Resource_ANSI) // Resource_ANSI is a pass-through(OpenCascade)
        return strSource;

#if OCC_VERSION_HEX >= OCC_VERSION_CHECK(7, 4, 0)
    if (m_srcEncoding == Resource_FormatType_UTF8)
        return strSource;

    TCollection_ExtendedString extStr;
    Resource_Unicode::ConvertFormatToUnicode(m_srcEncoding, strSource.c_str(), extStr);
    return to_stdString(extStr);
#else
    return strSource;
#endif
}

#if 0
void DxfReader::Internal::OnReadPolyline(const Dxf_POLYLINE& polyline)
{
    const auto& vertices = polyline.vertices;
    if (polyline.flags & Dxf_POLYLINE::Flag::PolyfaceMesh) {
        const int meshVertexCount = polyline.polygonMeshMVertexCount;
        TColgp_Array1OfPnt nodes(1, meshVertexCount);
        for (int i = 0; i < meshVertexCount; ++i)
            nodes.ChangeValue(i + 1) = this->toPnt(vertices.at(i).point);

        const int meshFaceCount = polyline.polygonMeshNVertexCount;
        std::vector<Poly_Triangle> vecTriangle;
        vecTriangle.reserve(meshFaceCount);
        for (int i = 0; i < meshFaceCount; ++i) {
            const Dxf_POLYLINE::Vertex& face = vertices.at(meshVertexCount + i);
            const auto meshVertex1 = std::abs(face.polyfaceMeshVertex1);
            const auto meshVertex2 = std::abs(face.polyfaceMeshVertex2);
            const auto meshVertex3 = std::abs(face.polyfaceMeshVertex3);
            const auto meshVertex4 = std::abs(face.polyfaceMeshVertex4);
            vecTriangle.emplace_back(meshVertex1, meshVertex2, meshVertex3);
            if (meshVertex4 != 0 && meshVertex3 != meshVertex4)
                vecTriangle.emplace_back(meshVertex1, meshVertex3, meshVertex4);
        }

        Poly_Array1OfTriangle triangles(1, static_cast<int>(vecTriangle.size()));
        for (unsigned i = 0; i < vecTriangle.size(); ++i)
            triangles.ChangeValue(i + 1) = vecTriangle.at(i);

        this->addShape(BRepUtils::makeFace(new Poly_Triangulation(nodes, triangles)));
    }
    else {
        const bool isPolylineClosed = polyline.flags & Dxf_POLYLINE::Flag::Closed;
        const int nodeCount = CppUtils::safeStaticCast<int>(vertices.size() + (isPolylineClosed ? 1 : 0));
        MeshUtils::Polygon3dBuilder polygonBuilder(nodeCount);
        for (unsigned i = 0; i < vertices.size(); ++i)
            polygonBuilder.setNode(i + 1, this->toPnt(vertices.at(i).point));

        if (isPolylineClosed)
            polygonBuilder.setNode(nodeCount, this->toPnt(vertices.at(0).point));

        polygonBuilder.finalize();
        this->addShape(BRepUtils::makeEdge(polygonBuilder.get()));
    }
}

void DxfReader::Internal::OnReadPoint(const DxfCoords& s)
{
    const TopoDS_Vertex vertex = BRepBuilderAPI_MakeVertex(this->toPnt(s));
    this->addShape(vertex);
}

void DxfReader::Internal::OnReadText(const Dxf_TEXT& text)
{
    if (!m_params.importAnnotations)
        return;

    const std::string layerName = this->LayerName();
    if (startsWith(layerName, "BLOCKS"))
        return;

    const Dxf_STYLE* ptrStyle = this->findStyle(text.styleName);
    std::string fontName = ptrStyle ? ptrStyle->name : m_params.fontNameForTextObjects;
    // "ARIAL_NARROW" -> "ARIAL NARROW"
    if (toLowerCase_C(fontName) == "arial_narrow")
        fontName.replace(5, 1, " ");

    const double fontHeight = 1.4 * text.height * m_params.scaling;
    Font_BRepFont brepFont;
    brepFont.SetWidthScaling(static_cast<float>(text.relativeXScaleFactorWidth));
    if (!brepFont.Init(fontName.c_str(), Font_FA_Regular, fontHeight/*, Font_StrictLevel_Aliases*/)) {
        m_messenger->emitWarning(fmt::format("Font_BRepFont is null for '{}'", fontName));
        return;
    }

    using DxfHJustification = Dxf_TEXT::HorizontalJustification;
    using DxfVJustification = Dxf_TEXT::VerticalJustification;
    // TEXT justification is subtle(eg baseline and fit modes)
    // See doc https://ezdxf.readthedocs.io/en/stable/tutorials/text.html
    const DxfHJustification hjust = text.horizontalJustification;
    Graphic3d_HorizontalTextAlignment hAlign = Graphic3d_HTA_LEFT;
    if (hjust == DxfHJustification::Center || hjust == DxfHJustification::Middle)
        hAlign = Graphic3d_HTA_CENTER;
    else if (hjust == DxfHJustification::Right)
        hAlign = Graphic3d_HTA_RIGHT;

    const DxfVJustification vjust = text.verticalJustification;
    Graphic3d_VerticalTextAlignment vAlign = Graphic3d_VTA_TOP;
    if (vjust == DxfVJustification::Baseline)
        vAlign = Graphic3d_VTA_TOPFIRSTLINE;
    else if (vjust == DxfVJustification::Bottom)
        vAlign = Graphic3d_VTA_BOTTOM;
    else if (vjust == DxfVJustification::Middle)
        vAlign = Graphic3d_VTA_CENTER;

    // Alignment point
    const bool applyFirstAlignPnt =
        hjust == DxfHJustification::Left
        || vjust == DxfVJustification::Baseline
        ;

    const DxfCoords& alignPnt = applyFirstAlignPnt ? text.firstAlignmentPoint : text.secondAlignmentPoint;
    const gp_Pnt pt = this->toPnt(alignPnt);

    gp_Vec xAxisDir = gp::DX();
    if (hjust == DxfHJustification::Aligned || hjust == DxfHJustification::Fit) {
        const gp_Pnt p1 = this->toPnt(text.firstAlignmentPoint);
        const gp_Pnt p2 = this->toPnt(text.secondAlignmentPoint);
        xAxisDir = gp_Vec{p1, p2};

        // Ensure non-null x-axis direction
        if (xAxisDir.Magnitude() < gp::Resolution())
            xAxisDir = gp::DX();
    }

    // If rotation angle is non-null and x-axis direction defaults to standard Ox then set x-axis
    // so it matches rotation angle
    xAxisDir.Normalize();
    if (!MathUtils::fuzzyIsNull(text.rotationAngle)
        && xAxisDir.IsEqual(gp::DX(), Precision::Confusion(), Precision::Angular()))
    {
        gp_Trsf rotTrsf;
        rotTrsf.SetRotation(gp_Ax1(pt, gp::DZ()), MathUtils::degreeToRadian(text.rotationAngle));
        xAxisDir = gp::DX().Transformed(rotTrsf);
    }

    const gp_Dir extDir = toOccDir(text.extrusionDirection);
    const gp_Ax3 locText(pt, extDir, xAxisDir);
    Font_BRepTextBuilder brepTextBuilder;
    const auto occTextStr = string_conv<NCollection_String>(text.str);
    const TopoDS_Shape shapeText = brepTextBuilder.Perform(brepFont, occTextStr, locText, hAlign, vAlign);
    this->addShape(shapeText);
}

void DxfReader::Internal::OnReadMText(const Dxf_MTEXT& text)
{
    if (!m_params.importAnnotations)
        return;

    const gp_Pnt pt = this->toPnt(text.insertionPoint);
    const std::string layerName = this->LayerName();
    if (startsWith(layerName, "BLOCKS"))
        return;

    const std::string& fontName = m_params.fontNameForTextObjects;
    const double fontHeight = 1.4 * text.height * m_params.scaling;
    Font_BRepFont brepFont;
    if (!brepFont.Init(fontName.c_str(), Font_FA_Regular, fontHeight)) {
        m_messenger->emitWarning(fmt::format("Font_BRepFont is null for '{}'", fontName));
        return;
    }

    const int ap = static_cast<int>(text.attachmentPoint);
    Graphic3d_HorizontalTextAlignment hAlign = Graphic3d_HTA_LEFT;
    if (ap == 2 || ap == 5 || ap == 8)
        hAlign = Graphic3d_HTA_CENTER;
    else if (ap == 3 || ap == 6 || ap == 9)
        hAlign = Graphic3d_HTA_RIGHT;

    Graphic3d_VerticalTextAlignment vAlign = Graphic3d_VTA_TOP;
    if (ap == 4 || ap == 5 || ap == 6)
        vAlign = Graphic3d_VTA_CENTER;
    else if (ap == 7 || ap == 8 || ap == 9)
        vAlign = Graphic3d_VTA_BOTTOM;

    // Ensure non-null x-axis direction
    gp_Vec xAxisDir = toOccVec(text.xAxisDirection);
    if (xAxisDir.Magnitude() < gp::Resolution())
        xAxisDir = gp::DX();

    // If rotation angle is non-null and x-axis direction defaults to standard Ox then set x-axis
    // so it matches rotation angle
    xAxisDir.Normalize();
    if (!MathUtils::fuzzyIsNull(text.rotationAngle)
        && xAxisDir.IsEqual(gp::DX(), Precision::Confusion(), Precision::Angular()))
    {
        gp_Trsf rotTrsf;
        rotTrsf.SetRotation(gp_Ax1(pt, gp::DZ()), MathUtils::degreeToRadian(text.rotationAngle));
        xAxisDir = gp::DX().Transformed(rotTrsf);
    }

    const auto occTextStr = string_conv<NCollection_String>(text.str);
    const gp_Dir extDir = toOccDir(text.extrusionDirection);
    const gp_Ax3 locText(pt, extDir, xAxisDir);
    Font_BRepTextBuilder brepTextBuilder;
#if OCC_VERSION_HEX >= OCC_VERSION_CHECK(7, 5, 0)
    auto textFormat = makeOccHandle<Font_TextFormatter>();
    textFormat->SetupAlignment(hAlign, vAlign);
    textFormat->Append(occTextStr, *brepFont.FTFont());
    /* Font_TextFormatter computes weird ResultWidth() so wrapping is currently broken
    if (text.acadHasColumnInfo && text.acadColumnInfo_Width > 0.) {
        textFormat->SetWordWrapping(true);
        textFormat->SetWrapping(text.acadColumnInfo_Width);
    }
    */
    textFormat->Format();
    const TopoDS_Shape shapeText = brepTextBuilder.Perform(brepFont, textFormat, locText);
#else
    const TopoDS_Shape shapeText = brepTextBuilder.Perform(brepFont, occTextStr, locText, hAlign, vAlign);
#endif

    this->addShape(shapeText);
}

// Excerpted from FreeCad/src/Mod/Import/App/ImpExpDxf
void DxfReader::Internal::OnReadSpline(const Dxf_SPLINE& spline)
{
    // https://documentation.help/AutoCAD-DXF/WS1a9193826455f5ff18cb41610ec0a2e719-79e1.htm
    try {
        OccHandle<Geom_BSplineCurve> geom;
        if (!spline.controlPoints.empty())
            geom = createSplineFromPolesAndKnots(spline);
        else if (!spline.fitPoints.empty())
            geom = createInterpolationSpline(spline);

        if (geom.IsNull())
            throw Standard_Failure("Geom_BSplineCurve object is null");

        const TopoDS_Edge edge = BRepBuilderAPI_MakeEdge(geom);
        this->addShape(edge);
    }
    catch (const Standard_Failure& err) {
#ifdef MAYO_IO_DXF_DEBUG_TRACE
        std::cout << "ERROR DxfReader::OnReadSpline() -- " << err.GetMessageString() << std::endl;
#endif
        m_messenger->emitWarning(
            fmt::format("DxfReader - Failed to create bspline({})", err.GetMessageString())
        );
    }
}

void DxfReader::Internal::OnReadDimension(const DxfCoords& s, const DxfCoords& e, const DxfCoords& point, double rotation)
{
    if (m_params.importAnnotations) {
        // TODO
        std::stringstream sstr;
        sstr << "DxfReader::OnReadDimension() - Not yet implemented" << std::endl
             << "    s: " << s.x << ", " << s.y << ", " << s.z << std::endl
             << "    e: " << e.x << ", " << e.y << ", " << e.z << std::endl
             << "    point: " << point.x << ", " << point.y << ", " << point.z << std::endl
             << "    rotation: " << rotation << std::endl;
        m_messenger->emitWarning(sstr.str());
    }
}

void DxfReader::Internal::OnReadSolid(const Dxf_SOLID& solid)
{
    Dxf_QuadBase quad = solid;
    if (solid.hasCorner4) {
        // See https://ezdxf.readthedocs.io/en/stable/dxfentities/solid.html
        std::swap(quad.corner3, quad.corner4);
    }

    try {
        const TopoDS_Face face = makeFace(quad);
        if (!face.IsNull())
            this->addShape(face);
    }
    catch (...) {
        m_messenger->emitError("OnReadSolid() failed");
    }
}
#endif

TopoDS_Shape DxfReader::Internal::createBlockShape(const Dxf_BLOCK& block)
{
    static const OccBlock defaultOccBlock{ BlockState::Unvisited, TopoDS_Shape{} };
    auto [it, inserted] = m_mapOccBlock.try_emplace(block.name, defaultOccBlock);
    OccBlock& occBlock = it->second;
    switch (occBlock.state) {
    case BlockState::Resolved:
        return occBlock.shape;
    case BlockState::Visiting:
        throw std::runtime_error("Cyclic block reference detected");
        break;
    case BlockState::Unvisited:
        occBlock.state = BlockState::Visiting;
        break;
    }

    TopoDS_Shape blockShape = BRepUtils::makeEmptyCompound();
    for (const Dxf_EntityVariant& entityVar : block.entities)
        BRepUtils::addShape(&blockShape, this->createEntityShape(entityVar));

    occBlock.state = BlockState::Resolved;
    occBlock.shape = blockShape;
    return blockShape;
}

TopoDS_Shape DxfReader::Internal::createEntityShape(const Dxf_EntityVariant& entityVar)
{
    const TopoDS_Shape entityShape = std::visit(Cpp::Overloaded{
        [](std::monostate) { return TopoDS_Shape{}; },
        [=](std::reference_wrapper<const Dxf_3DFACE> obj) { return createShape(obj); },
        [=](std::reference_wrapper<const Dxf_ARC> obj) { return createShape(obj); },
        [=](std::reference_wrapper<const Dxf_CIRCLE> obj) { return createShape(obj); },
        [=](std::reference_wrapper<const Dxf_ELLIPSE> obj) { return createShape(obj); },
        [=](std::reference_wrapper<const Dxf_INSERT> obj) { return createShape(obj); },
        [=](std::reference_wrapper<const Dxf_LINE> obj) { return createShape(obj); },
        [=](std::reference_wrapper<const Dxf_LWPOLYLINE> obj) { return createShape(obj); },
        [=](std::reference_wrapper<const Dxf_MTEXT> obj) { return createShape(obj); },
        [=](std::reference_wrapper<const Dxf_POINT> obj) { return createShape(obj); },
        [=](std::reference_wrapper<const Dxf_POLYLINE> obj) { return createShape(obj); },
        [=](std::reference_wrapper<const Dxf_SOLID> obj) { return createShape(obj); },
        [=](std::reference_wrapper<const Dxf_SPLINE> obj) { return createShape(obj); },
        [=](std::reference_wrapper<const Dxf_TEXT> obj) { return createShape(obj); }
    }, entityVar);
    return entityShape;
}

TopoDS_Shape DxfReader::Internal::createShape(const Dxf_3DFACE& face)
{
    try {
        return makeFace(face);
    }
    catch (...) {
        m_messenger->emitError("createShape(3DFACE) failed");
        return {};
    }
}

TopoDS_Shape DxfReader::Internal::createShape(const Dxf_ARC& arc)
{
    if (arc.radius <= Precision::Confusion()) {
        m_messenger->emitError("ARC radius is null or degenerated");
        return {};
    }

    const Placement pl = makePlacementFromOcs(arc.centerPoint, arc.extrusionDirection);

    const gp_Circ circ{pl.ax2, arc.radius};

    const double a1d = normalizeAngleDeg(arc.startAngle);
    const double a2d = normalizeAngleDeg(arc.endAngle);
    if (std::abs(a1d - a2d) <= Precision::Angular())
        return {};

    const double a1 = MathUtils::degreeToRadian(a1d);
    const double a2 = MathUtils::degreeToRadian(a2d);

    const gp_Pnt& c = pl.ax2.Location();
    const gp_Pnt p1 = pointOnCircle(c, arc.radius, a1, pl.frame.u, pl.frame.v);
    const gp_Pnt p2 = pointOnCircle(c, arc.radius, a2, pl.frame.u, pl.frame.v);
    return makeExtrusionShape(BRepBuilderAPI_MakeEdge(circ, p1, p2), arc.thickness, pl.frame.w);
}

TopoDS_Shape DxfReader::Internal::createShape(const Dxf_CIRCLE& circle)
{
    if (circle.radius <= Precision::Confusion()) {
        m_messenger->emitError("CIRCLE radius is null or quasi null");
        return {};
    }

    const Placement pl = makePlacementFromOcs(circle.centerPoint, circle.extrusionDirection);
    const gp_Circ circ{pl.ax2, circle.radius};
    return makeExtrusionShape(BRepBuilderAPI_MakeEdge(circ), circle.thickness, pl.frame.w);
}

TopoDS_Shape DxfReader::Internal::createShape(const Dxf_ELLIPSE& ellipse)
{
    if (ellipse.ratioMinorMajorAxis <= Precision::Confusion()) {
        m_messenger->emitError("ELLIPSE ratio is null or quasi null");
        return {};
    }

    Placement pl = makePlacementFromOcs(ellipse.centerPoint, ellipse.extrusionDirection);

    const gp_Vec majorw =
        gp_Vec{pl.frame.u} * ellipse.majorAxisEndPoint.x
        + gp_Vec{pl.frame.v} * ellipse.majorAxisEndPoint.y
        + gp_Vec{pl.frame.w} * ellipse.majorAxisEndPoint.z
    ;
    const double rmajor = majorw.Magnitude();
    if (rmajor <= Precision::Confusion()) {
        m_messenger->emitError("ELLIPSE major axis is null or quasi null");
        return {};
    }

    const double rminor = ellipse.ratioMinorMajorAxis * rmajor;
    if (rminor <= Precision::Confusion()) {
        m_messenger->emitError("ELLIPSE minor axis is null or quasi null");
        return {};
    }

    pl.ax2.SetXDirection(gp_Dir{majorw});

    const gp_Elips elips(pl.ax2, rmajor, rminor);

    // Build edge, complete or partial
    TopoDS_Edge edge;
    const double u1 = ellipse.startParam;
    const double u2 = ellipse.endParam;
    if (std::abs(u1 - u2) <= Precision::Angular())
        edge = BRepBuilderAPI_MakeEdge(elips);
    else
        edge = BRepBuilderAPI_MakeEdge(elips, u1, u2);

    return makeExtrusionShape(BRepBuilderAPI_MakeEdge(elips), ellipse.thickness, pl.frame.w);
}

TopoDS_Shape DxfReader::Internal::createShape(const Dxf_INSERT& insert)
{
    if (!insert.isVisible)
        return {};

    const Dxf_BLOCK* blockPtr = this->findBlock(insert.blockName);
    if (!blockPtr)
        return {}; // TODO Emit error message

    const Dxf_BLOCK& block = *blockPtr;

    // Shape for block content(block frame, non transformed)
    TopoDS_Shape content = this->createBlockShape(block);
    if (content.IsNull())
        return {};

    // OCS frame of the INSERT
    const Frame frame = makeOcsFrame(toOccDir(insert.extrusionDirection));

    // Parameters for grid-like insertion
    const int rows = std::max(1, insert.rowCount);
    const int cols = std::max(1, insert.columnCount);

    // Check if uniform scale
    const bool unitScale = isUnitScale(insert.scaleFactor);

    // Create shape for the result
    TopoDS_Compound result = BRepUtils::makeEmptyCompound();

    // Common pre-computations
    const gp_Pnt insertPnt_wcs = ocsPointToWcs(insert.insertPoint, frame);
    const gp_Vec blockPnt_wcs = ocsVecToWcs(block.basePoint, frame);
    const double theta = MathUtils::degreeToRadian(insert.rotationAngle);
    const double rowSpacing = insert.rowSpacing;
    const double colSpacing = insert.columnSpacing;
    const gp_Vec uframe{frame.u};
    const gp_Vec vframe{frame.v};

    for (int j = 0; j < rows; ++j) {
        for (int i = 0; i < cols; ++i) {
            // Grid offset along frame u/v
            const gp_Vec gridOffset = uframe * (rowSpacing * i) + vframe * (colSpacing * j);
            const gp_Pnt Pij = insertPnt_wcs.Translated(gridOffset);

            TopoDS_Shape instance;

            if (unitScale) {
                const gp_Trsf scaleTrsf = unitScaleTrsf(Pij, frame, insert.scaleFactor);
                const gp_Trsf rotationTrsf = GeomUtils::makeRotation(gp_Ax1{Pij, frame.w}, theta);
                gp_Trsf trsf = GeomUtils::makeTranslation(-blockPnt_wcs);
                trsf = scaleTrsf * trsf;
                trsf = rotationTrsf * trsf;
                instance = content.Located(TopLoc_Location(trsf));
            } else {
                // Non-unit scale -> GTransform
                // Linear L = R(w,theta) * S_diag_ocs
                // Translation t = -L*B + (I-L)*Pij

                // U = [u v w]
                const gp_Mat U(
                    frame.u.X(), frame.v.X(), frame.w.X(),
                    frame.u.Y(), frame.v.Y(), frame.w.Y(),
                    frame.u.Z(), frame.v.Z(), frame.w.Z()
                );
                const DxfScale& sf = insert.scaleFactor;
                const gp_Mat Sdiag(
                    sf.x, 0,    0,
                    0,    sf.y, 0,
                    0,    0,    sf.z
                );
                const gp_Mat Ms = U * Sdiag * U.Transposed();

                const gp_Trsf R = GeomUtils::makeRotation(gp_Ax1{gp::Origin(), frame.w}, theta);
                const gp_Mat Mr = R.VectorialPart();
                const gp_Mat L = Mr * Ms;

                const gp_XYZ LB = L * blockPnt_wcs.XYZ();
                const gp_XYZ LP = L * Pij.XYZ();
                const gp_XYZ tXYZ = Pij.XYZ() - LB - LP + Pij.XYZ(); // (I - L)*Pij - L*B

                gp_GTrsf G;
                G.SetVectorialPart(L);
                G.SetTranslationPart(tXYZ);

                instance = BRepBuilderAPI_GTransform(content, G, true/*copy*/).Shape();
            }

            BRepUtils::addShape(&result, instance);
        }
    }

    return result;
}

TopoDS_Shape DxfReader::Internal::createShape(const Dxf_LINE& line)
{
    const Frame frame = makeOcsFrame(toOccDir(line.extrusionDirection));
    const gp_Pnt p1 = ocsPointToWcs(line.startPoint, frame);
    const gp_Pnt p2 = ocsPointToWcs(line.endPoint, frame);
    if (p1.SquareDistance(p2) <= Precision::SquareConfusion())
        return {};

    return makeExtrusionShape(BRepBuilderAPI_MakeEdge(p1, p2), line.thickness, frame.w);
}

TopoDS_Shape DxfReader::Internal::createShape(const Dxf_LWPOLYLINE& polyline)
{
    // Create OCC curve corresponding to arc via bulge
    auto makeArcFromBulge = [](
            const gp_Pnt& p0, const gp_Pnt& p1, double bulge, const gp_Dir& planeNormal
        ) -> OccHandle<Geom_TrimmedCurve>
    {
        gp_Vec chord(p0, p1);
        const double c = chord.Magnitude();
        if (c <= gp::Resolution() || MathUtils::fuzzyIsNull(bulge))
            return {};

        gp_Vec p = gp_Vec{planeNormal} ^ chord.Normalized(); // normal × chord
        if (p.SquareMagnitude() <= Precision::SquareConfusion())
            return {};

        p.Normalize();

        // Sagitta s = (bulge * c) / 2
        const double s = (bulge * c) * 0.5;
        const gp_Pnt m = p0.Translated(chord * 0.5);
        return GC_MakeArcOfCircle(p0, m.Translated(p * s), p1);
    };

    const size_t n = polyline.vertices.size();
    if (n < 2)
        return {};

    const bool isClosed = (polyline.flag & 1u) != 0u;
    const Placement pl = makePlacementFromOcs({0., 0., polyline.elevation}, polyline.extrusionDirection);
    const gp_Dir& normal = pl.ax2.Direction();

    auto makePolar = [&](const Dxf_LWPOLYLINE::Vertex& vertex) -> gp_Pnt {
        const gp_Vec vec = gp_Vec{pl.frame.u} * vertex.x + gp_Vec{pl.frame.v} * vertex.y;
        return pl.ax2.Location().Translated(vec);
    };

    BRepBuilderAPI_MakeWire wireBuilder;
    for (size_t i = 0; i + 1 < n; ++i) {
        const auto& v0 = polyline.vertices.at(i);
        const auto& v1 = polyline.vertices.at(i+1);
        const gp_Pnt p0 = makePolar(v0);
        const gp_Pnt p1 = makePolar(v1);

        if (MathUtils::fuzzyIsNull(v0.bulge)) {
            wireBuilder.Add(BRepBuilderAPI_MakeEdge(p0, p1));
        } else {
            OccHandle<Geom_TrimmedCurve> arc = makeArcFromBulge(p0, p1, v0.bulge, normal);
            if (!arc.IsNull())
                wireBuilder.Add(BRepBuilderAPI_MakeEdge(arc));
            else
                wireBuilder.Add(BRepBuilderAPI_MakeEdge(p0, p1));
        }
    }

    if (isClosed) {
        const auto& vL = polyline.vertices.at(n - 1);
        const auto& vF = polyline.vertices.at(0);
        const gp_Pnt p0 = makePolar(vL);
        const gp_Pnt p1 = makePolar(vF);

        if (MathUtils::fuzzyIsNull(vL.bulge)) {
            wireBuilder.Add(BRepBuilderAPI_MakeEdge(p0, p1));
        } else {
            OccHandle<Geom_TrimmedCurve> arc = makeArcFromBulge(p0, p1, vL.bulge, normal);
            if (arc)
                wireBuilder.Add(BRepBuilderAPI_MakeEdge(arc));
            else
                wireBuilder.Add(BRepBuilderAPI_MakeEdge(p0, p1));
        }
    }

    if (!wireBuilder.IsDone())
        return {}; // TODO Emit error message?

    if (isClosed) {
        const gp_Pln plane(pl.ax2.Location(), normal);
        BRepBuilderAPI_MakeFace faceBuilder(plane, wireBuilder.Wire(), true/*inside*/);
        if (faceBuilder.IsDone())
            return makeExtrusionShape(faceBuilder.Face(), polyline.thickness, pl.frame.w);
    }

    return makeExtrusionShape(wireBuilder.Wire(), polyline.thickness, pl.frame.w);
}

TopoDS_Shape DxfReader::Internal::createShape(const Dxf_MTEXT& mtext)
{
    return {};
}

TopoDS_Shape DxfReader::Internal::createShape(const Dxf_POINT& point)
{
    return {};
}

TopoDS_Shape DxfReader::Internal::createShape(const Dxf_POLYLINE& polyline)
{
    return {};
}

TopoDS_Shape DxfReader::Internal::createShape(const Dxf_SOLID& solid)
{
    Dxf_QuadBase quad = solid;
    if (solid.hasCorner4) {
        // See https://ezdxf.readthedocs.io/en/stable/dxfentities/solid.html
        std::swap(quad.corner3, quad.corner4);
    }

    try {
        return makeFace(quad);
    }
    catch (...) {
        m_messenger->emitError("createShape(Dxf_SOLID) failed");
        return {};
    }
}

TopoDS_Shape DxfReader::Internal::createShape(const Dxf_SPLINE& spline)
{
    return {};
}

TopoDS_Shape DxfReader::Internal::createShape(const Dxf_TEXT& text)
{
    return {};
}

void DxfReader::Internal::ReportError(const std::string& msg)
{
    m_messenger->emitError(msg);
}

gp_Pnt DxfReader::Internal::toPnt(const DxfCoords& coords) const
{
    double sp1 = coords.x;
    double sp2 = coords.y;
    double sp3 = coords.z;
    if (!MathUtils::fuzzyEqual(m_params.scaling, 1.)) {
        sp1 = sp1 * m_params.scaling;
        sp2 = sp2 * m_params.scaling;
        sp3 = sp3 * m_params.scaling;
    }

    return gp_Pnt{sp1, sp2, sp3};
}

void DxfReader::Internal::addShape(const TopoDS_Shape& shape, const Dxf_BaseEntity& srcEntity)
{
#if 0
    const Dxf_LAYER* layer = m_internal->findLayer(srcEntity.layerName);
    DxfColorIndex colorId = srcEntity.colorId;
    if (colorId == dxfColorByLayer && layer)
        colorId = layer->colorId;

    TDF_Label layerLabel;
    TopoDS_Shape layerShape;
    if (layer) {
        layerLabel = Cpp::findValue(srcEntity.layerName, m_mapOccLayerLabel);
        if (layerLabel.IsNull())
            layerLabel = m_targetDoc->xcaf().layerTool()->AddLayer(to_OccExtString(srcEntity.layerName));

        layerShape = Cpp::findValue(srcEntity.layerName, m_mapOccLayerShape);
        if (layerShape.IsNull())
            layerShape = BRepUtils::makeEmptyCompound();
    }

    if (layerShape) {
        BRepUtils::addShape(&layerShape, shape);
    }

    // TODO Handle color

    if (layerLabel)
        m_targetDoc->xcaf().layerTool()->SetLayer();

    // BRepUtils::addShape(&comp, entity.shape);

    const Entity newEntity{ m_ColorIndex, shape };
    const std::string layerName = this->LayerName();
    auto itFound = m_layers.find(layerName);
    if (itFound != m_layers.end()) {
        std::vector<DxfReader::Entity>& vecEntity = itFound->second;
        vecEntity.push_back(newEntity);
    }
    else {
        decltype(m_layers)::value_type pair(std::move(layerName), { newEntity });
        m_layers.insert(std::move(pair));
    }
#endif
}

TopoDS_Face DxfReader::Internal::makeFace(const Dxf_QuadBase& quad)
{
    const gp_Pnt p1 = toOccPnt(quad.corner1);
    const gp_Pnt p2 = toOccPnt(quad.corner2);
    const gp_Pnt p3 = toOccPnt(quad.corner3);
    const gp_Pnt p4 = toOccPnt(quad.corner4);

    const double pntTolerance = Precision::Confusion();
    if (p1.IsEqual(p2, pntTolerance) || p1.IsEqual(p3, pntTolerance) || p2.IsEqual(p3, pntTolerance))
        return {};

    TopoDS_Face face;
    BRepBuilderAPI_MakeWire makeWire;
    makeWire.Add(BRepBuilderAPI_MakeEdge(p1, p2));
    makeWire.Add(BRepBuilderAPI_MakeEdge(p2, p3));
    if (quad.hasCorner4 && !p3.IsEqual(p4, pntTolerance) && !p1.IsEqual(p4, pntTolerance)) {
        makeWire.Add(BRepBuilderAPI_MakeEdge(p3, p4));
        makeWire.Add(BRepBuilderAPI_MakeEdge(p4, p1));
    }
    else {
        makeWire.Add(BRepBuilderAPI_MakeEdge(p3, p1));
    }

    if (makeWire.IsDone())
        face = BRepBuilderAPI_MakeFace(makeWire.Wire(), true/*onlyPlane*/);

    return face;
}

// Excerpted from FreeCad/src/Mod/Import/App/ImpExpDxf
OccHandle<Geom_BSplineCurve> DxfReader::Internal::createSplineFromPolesAndKnots(const Dxf_SPLINE& spline)
{
    if (spline.weights.size() > spline.controlPoints.size())
        return {};

    const bool isPeriodic = (spline.flags & Dxf_SPLINE::Periodic) != 0;

    // Handle poles
    const auto iNumPoles = CppUtils::safeStaticCast<int>(spline.controlPoints.size());
    TColgp_Array1OfPnt occPoles(1, iNumPoles);
    for (const DxfCoords& pnt : spline.controlPoints) {
        const auto iPnt = CppUtils::safeStaticCast<int>(&pnt - &spline.controlPoints.front());
        occPoles.ChangeValue(iPnt + 1) = gp_Pnt{pnt.x, pnt.y, pnt.z};
    }

    // Handle knots and mults
    const auto iNumKnots = CppUtils::safeStaticCast<int>(spline.knots.size());
    TColStd_Array1OfReal occKnots(1, iNumKnots);
    std::copy(spline.knots.cbegin(), spline.knots.cend(), occKnots.begin());

    const auto iNumUniqueKnots = BSplCLib::KnotsLength(occKnots, isPeriodic);
    TColStd_Array1OfReal occUniqueKnots(1, iNumUniqueKnots);
    TColStd_Array1OfInteger occMults(1, iNumUniqueKnots);
    BSplCLib::Knots(occKnots, std::ref(occUniqueKnots), std::ref(occMults), isPeriodic);

    // Handle weights
    TColStd_Array1OfReal occWeights(1, iNumPoles);
    if (spline.weights.size() == spline.controlPoints.size())
        std::copy(spline.weights.cbegin(), spline.weights.cend(), occWeights.begin());
    else
        std::fill(occWeights.begin(), occWeights.end(), 1.); // Non-rational

#ifdef MAYO_IO_DXF_DEBUG_TRACE
    // Debug traces
    std::cout << std::endl << "createSplineFromPolesAndKnots()";
    std::cout << "\n    degree: " << spline.degree;
    std::cout << "\n    flags: " << spline.flags;
    std::cout << "\n    isPeriodic: " << isPeriodic;
    std::cout << "\n    numPoles: " << iNumPoles;

    std::cout << "\n    numKnots: " << iNumKnots;
    std::cout << "\n    occKnots: ";
    for (double uknot : occKnots)
        std::cout << uknot << ", ";

    std::cout << "\n    numUniqueKnots: " << iNumUniqueKnots;
    std::cout << "\n    occUniqueKnots: ";
    for (double uknot : occUniqueKnots)
        std::cout << uknot << ", ";

    std::cout << "\n    occMults: ";
    for (int mult : occMults)
        std::cout << mult << ", ";

    std::cout << "\n    numStartTangents: " << spline.startTangents.size();
    std::cout << "\n    numEndTangents: " << spline.endTangents.size();
    std::cout << "\n    BSplCLib::NbPoles(): " << BSplCLib::NbPoles(spline.degree, isPeriodic, occMults);
    std::cout << std::endl;
#endif

    return new Geom_BSplineCurve(occPoles, occWeights, occUniqueKnots, occMults, spline.degree, isPeriodic);
}

// Excerpted from FreeCad/src/Mod/Import/App/ImpExpDxf
OccHandle<Geom_BSplineCurve> DxfReader::Internal::createInterpolationSpline(const Dxf_SPLINE& spline)
{
    const auto iNumPoints = CppUtils::safeStaticCast<int>(spline.fitPoints.size());

    // Handle poles
    auto fitpoints = makeOccHandle<TColgp_HArray1OfPnt>(1, iNumPoints);
    for (const DxfCoords& pnt : spline.fitPoints) {
        const auto iPnt = CppUtils::safeStaticCast<int>(&pnt - &spline.fitPoints.front());
        fitpoints->ChangeValue(iPnt + 1) = gp_Pnt{pnt.x, pnt.y, pnt.z};
    }

    const bool isPeriodic = (spline.flags & Dxf_SPLINE::Periodic) != 0;
    GeomAPI_Interpolate interp(fitpoints, isPeriodic, Precision::Confusion());
    interp.Perform();
    return interp.Curve();
}

} // namespace Mayo::IO
