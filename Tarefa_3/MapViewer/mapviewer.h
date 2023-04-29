#ifndef MAPVIEWER_H
#define MAPVIEWER_H

#include "qwindowdefs.h"
#include <QMainWindow>
#include <QPainter>
#include <QPixmap>
#include <QFile>
#include <QDebug>
#include <QTimer>

#include <cstdio>
#include <utility>

QT_BEGIN_NAMESPACE
namespace Ui { class MapViewer; }
QT_END_NAMESPACE

class Map
{
    std::vector<std::vector<double>> map;
    int rowCells;
    int columnCells;

    int robotX;
    int robotY;
    int robotSensors;
    std::vector<std::pair<int, int>> sensorPositions;

public:
    Map()
    {

    }

    Map(int nRows, int nColumns, int nSensors)
    {
        rowCells = nRows;
        columnCells = nColumns;
        robotSensors = nSensors;

        map.resize(rowCells);
        for(int c = 0; c < rowCells; ++c)
        {
            map.at(c).resize(columnCells);
        }
    }

    void setBel(int x, int y, double belief)
    {
        if(x < rowCells && y < columnCells)
        {
            map.at(x).at(y) = belief;
        }
    }

    void setRobotPos(int x, int y)
    {
        robotX = x;
        robotY = y;
    }

    void clearSensorPositions()
    {
        sensorPositions.clear();
    }

    void addSensorPosition(std::pair<int, int> pos)
    {
        sensorPositions.push_back(pos);
    }

    double getBel(int x, int y) const
    {
        if(x < rowCells && y < columnCells)
        {
            return map.at(x).at(y);
        }
        return 0.5;
    }

    QPoint getRobotPos() const
    {
        return QPoint(robotX, robotY);
    }

    int getRows() const
    {
        return rowCells;
    }

    int getColumns() const
    {
        return columnCells;
    }

    int getNSensors() const
    {
        return robotSensors;
    }

    std::pair<int, int> getSensor(int n) const
    {
        if(static_cast<unsigned int>(n) < sensorPositions.size())
            return sensorPositions.at(n);
        return std::pair<int, int>(0, 0);
    }

    ~Map()
    {
    }
};

class MapViewer : public QMainWindow
{
    Q_OBJECT

public:
    MapViewer(QWidget *parent = nullptr);
    ~MapViewer();

public slots:
    void updateInterface();

private:
    Ui::MapViewer *ui;
    Map *envMap;
    QPixmap mapImage;
    QTimer *uiTimer;
    bool updateFile;

    void readMapFile();

    void updateMapData();

    void drawBlock(int x, int y, QColor color);

    void drawRobot(int x, int y, QColor color);

    void drawMapGrid();

    void drawBelief();
};
#endif // MAPVIEWER_H
