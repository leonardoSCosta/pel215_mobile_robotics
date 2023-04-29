#include "mapviewer.h"
#include "ui_mapviewer.h"
#include <cstdio>
#include <utility>

MapViewer::MapViewer(QWidget *parent)
    : QMainWindow(parent)
      , ui(new Ui::MapViewer)
{
    ui->setupUi(this);

    uiTimer = new QTimer(this);
    connect(uiTimer, &QTimer::timeout,
            this,    &MapViewer::updateInterface);

    envMap = nullptr;
    mapImage = QPixmap(800, 800);
    readMapFile();
    updateFile = false;

    uiTimer->start(15);
}

MapViewer::~MapViewer()
{
    if(envMap != nullptr)
    {
        delete envMap;
    }
    delete ui;
}

void MapViewer::updateInterface()
{
    if(updateFile)
    {
        updateFile = false;
        readMapFile();
    }
    else
    {
        updateMapData();
        drawMapGrid();
        drawBelief();
        drawRobot(envMap->getRobotPos().x(),
                envMap->getRobotPos().y(), Qt::red);
    }
}

void MapViewer::readMapFile()
{
    FILE *mapFile;

    if((mapFile = fopen("../Simulacao/controllers/robotController/map_data.bin", "rb")) == nullptr)
    {
        return;
    }
    int nRows = 0, nColumns = 0, nSensors = 0;

    fread(&nRows, sizeof(int), 1, mapFile);
    fread(&nColumns, sizeof(int), 1, mapFile);
    fread(&nSensors, sizeof(int), 1, mapFile);

    if(nColumns > 0 || nRows > 0)
    {
        if(envMap != nullptr)
            delete envMap;

        envMap = new Map(nRows, nColumns, nSensors);
        fclose(mapFile);
    }

}

void MapViewer::updateMapData()
{
    if(envMap->getColumns() <= 0)
    {
        updateFile = true;
        return;
    }
    FILE *mapFile;

    if((mapFile = fopen("../Simulacao/controllers/robotController/map_data.bin", "rb")) == nullptr)
    {
        return;
    }

    int robotX = 0, robotY = 0, rows = 0;
    fread(&rows, sizeof(int), 1, mapFile);
    fseek(mapFile, 3 * sizeof(int), SEEK_SET);

    if(rows < 1)
        return;
    if(rows != envMap->getRows())
        updateFile = true;

    fread(&robotX, sizeof(int), 1, mapFile);
    fread(&robotY, sizeof(int), 1, mapFile);
    envMap->setRobotPos(robotX, robotY);

    int nRows = envMap->getRows(), nColumns = envMap->getColumns();
    double belief = 0.5;

    std::pair<int, int> sensor;
    envMap->clearSensorPositions();

    for(int n = 0; n < envMap->getNSensors(); ++n)
    {
        fread(&sensor.first, sizeof(int), 1, mapFile);
        fread(&sensor.second, sizeof(int), 1, mapFile);
        envMap->addSensorPosition(sensor);
    }

    for(int row = 0; row < nRows; ++row)
    {
        for(int column = 0; column < nColumns; ++column)
        {
            fread(&belief, sizeof(double), 1, mapFile);
            envMap->setBel(column, row, belief);
        }
    }

    fclose(mapFile);
}

void MapViewer::drawBlock(int x, int y, QColor color)
{
    if(envMap->getColumns() <= 0)
    {
        updateFile = true;
        return;
    }
    QPainter painter;
    float scale = mapImage.size().width()/envMap->getColumns();

    painter.begin(&mapImage);
    painter.translate(QPointF(0, mapImage.height()));
    painter.scale(scale, scale);
    //    painter.setRenderHint(QPainter::HighQualityAntẅẅialiasing);

    painter.setBrush(color);
    painter.setPen(QPen(Qt::black, 0.1));

    painter.drawRect(QRectF(x, -y, 1, -1));

    painter.end();

    ui->mapLabel->setPixmap(mapImage);
}

void MapViewer::drawRobot(int x, int y, QColor color)
{
    if(envMap->getColumns() <= 0)
    {
        updateFile = true;
        return;
    }

    QPainter painter;
    float scale = mapImage.size().width()/envMap->getColumns();
    float botSize = 0.4/(10.0/envMap->getColumns());

    painter.begin(&mapImage);
    painter.translate(QPointF(0, mapImage.height()));
    painter.scale(scale, scale);

    std::pair<int, int> sensor;
    painter.setPen(QPen(Qt::blue, 0.3));
    for(int n = 0; n < envMap->getNSensors(); ++n)
    {
        sensor = envMap->getSensor(n);
        painter.drawLine(QPointF(x + botSize/2.0, -y - botSize/6.0),
                QPointF(sensor.first, -sensor.second));
    }

    painter.setRenderHint(QPainter::HighQualityAntialiasing);
    painter.setBrush(color);
    painter.setPen(QPen(Qt::black, 0.1));
    painter.drawEllipse(QPointF(x + botSize/2.0, -y - botSize/6.0), botSize/2.0, botSize/2.0);

    //     painter.drawEllipse(QPointF(x, -y), 0.5, 0.5);

    painter.end();

    ui->mapLabel->setPixmap(mapImage);
}

void MapViewer::drawMapGrid()
{
    QPainter painter;
    float scale = mapImage.size().width()/envMap->getColumns();
    mapImage.fill(Qt::white);

    painter.begin(&mapImage);
    painter.translate(QPointF(0, mapImage.height()));
    painter.scale(scale, scale);

    painter.setBrush(Qt::transparent);
    painter.setPen(QPen(Qt::black, 0.1));

    for(int row = 0; row < envMap->getRows(); ++row)
    {
        painter.drawLine(0, -row, envMap->getColumns(), -row);
    }
    for(int column = 0; column < envMap->getColumns(); ++column)
    {
        painter.drawLine(column, 0, column, -envMap->getRows());
    }

    painter.end();
}

void MapViewer::drawBelief()
{
    double belief = 0.5;
    for(int row = 0; row < envMap->getRows(); ++row)
    {
        for(int column = 0; column < envMap->getColumns(); ++column)
        {
            belief = envMap->getBel(row, column);
            if(belief > 0)
            {
                drawBlock(row, column, QColor(255 - belief*255,
                            255 - belief*255,
                            255 - belief*255));
            }
        }
    }
}


