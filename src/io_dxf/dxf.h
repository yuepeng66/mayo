// dxf.h
// Copyright (c) 2009, Dan Heeks
// This program is released under the BSD license. See the file COPYING for details.
// modified 2018 wandererfan

// MAYO: file taken from FreeCad/src/Mod/Import/App/dxf.h -- commit #55292e9

#pragma once

#include "dxf_format_common.h"
#include "dxf_format_blocks.h"
#include "dxf_format_entities.h"
#include "dxf_format_tables.h"

#include <functional>
#include <fstream>
#include <iosfwd>
#include <list>
#include <unordered_map>
#include <unordered_set>
#include <string>
#include <string_view>
#include <vector>
#include <type_traits>

#include <gsl/span>

class CDxfRead {
public:
    CDxfRead(const char* filepath); // this opens the file
    virtual ~CDxfRead(); // this closes the file

    bool failed() const { return m_fail; }

    double mm(double value) const;

    const Dxf_BLOCK* findBlock(DxfStringRef name) const;
    const Dxf_LAYER* findLayer(DxfStringRef name) const;
    const Dxf_STYLE* findStyle(DxfStringRef name) const;

    void read();
    gsl::span<const Dxf_EntityVariant> allEntities() const { return m_entities; }

protected:
    std::streamsize gcount() const;
    virtual void getLine();
    virtual void ReportError(const std::string& /*msg*/) {}

    virtual bool setSourceEncoding(const std::string& /*codepage*/) { return true; }
    virtual std::string toUtf8(const std::string& strSource) { return strSource; }

private:
    std::ifstream m_ifs;

    bool m_fail = false;
    std::string m_str;
    std::string m_unusedLine;
    DxfUnit m_unit = DxfUnit::Millimeters;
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
    void handleCoordCode(int n, DxfCoords* coords);

    template<unsigned XCode, unsigned YCode, unsigned ZCode>
    void handleVectorCoordCode(int n, std::vector<DxfCoords>* ptrVecCoords);

    void handleCommonGroupCode(Dxf_BaseEntity* entity, int n);
    void handleCommonGroupCode(Dxf_BaseGeom2dEntity* entity, int n);

    void putLine(const std::string& value);

    void ReportError_readInteger(const char* context);

private:
    bool readEntity(
        const std::function<void()>& fnEntityHandler,
        const std::function<void(int)>& fnCodeHandler,
        std::string_view entityTypeName
    );

    template<typename EntityValue, typename Entity>
    void addEntity(Entity&& entity, std::vector<EntityValue>& entityStore);

    DxfStringRef cacheString(const std::string& str, bool* cacheHit = nullptr);
    std::list<std::string> m_stringPools;
    std::unordered_set<std::string_view> m_stringCache;

    DxfVersion m_version = DxfVersion::RUnknown;  // Version from $ACADVER variable in DXF

    // Code Page name from $DWGCODEPAGE or null if none/not read yet
    std::string m_codePage;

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
    std::vector<Dxf_EntityVariant> m_entities;

    std::unordered_map<std::string, std::function<bool()>> m_mapEntityHandler;

    Dxf_BLOCK* m_currentBlock = nullptr;
    std::vector<Dxf_BLOCK> m_blocks;
    std::vector<Dxf_STYLE> m_styles;
    std::vector<Dxf_LAYER> m_layers;
    std::unordered_map<DxfStringRef, const Dxf_BLOCK*> m_mapBlock;
    std::unordered_map<DxfStringRef, const Dxf_STYLE*> m_mapStyle;
    std::unordered_map<DxfStringRef, const Dxf_LAYER*> m_mapLayer;
};

namespace DxfPrivate {

enum class StringToErrorMode { Throw = 0x1, ReturnErrorValue = 0x2 };

double stringToDouble(
    const std::string& line, StringToErrorMode errorMode = StringToErrorMode::Throw
);

int stringToInt(
    const std::string& line, StringToErrorMode errorMode = StringToErrorMode::Throw
);

unsigned stringToUnsigned(
    const std::string& line, StringToErrorMode errorMode = StringToErrorMode::Throw
);

} // namespace DxfPrivate

template<unsigned XCode, unsigned YCode, unsigned ZCode>
void CDxfRead::handleCoordCode(int n, DxfCoords* coords)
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
void CDxfRead::handleVectorCoordCode(int n, std::vector<DxfCoords>* ptrVecCoords)
{
    if (n == XCode || ptrVecCoords->empty())
        ptrVecCoords->push_back({});

    this->handleCoordCode<XCode, YCode, ZCode>(n, &ptrVecCoords->back());
}

template<typename EntityValue, typename Entity>
void CDxfRead::addEntity(Entity&& entity, std::vector<EntityValue>& entityStore)
{
    static_assert(std::is_constructible_v<EntityValue, Entity&&>);
    entityStore.push_back(std::forward<Entity>(entity));
    if (m_currentBlock)
        m_currentBlock->entities.push_back(std::cref(entityStore.back()));
    else
        m_entities.push_back(std::cref(entityStore.back()));
}
