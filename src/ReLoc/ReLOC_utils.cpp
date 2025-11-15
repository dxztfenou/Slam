#include "ReLOC_utils.h"

#include <algorithm>


using namespace std;




#include <io.h>   // For access().
#include <sys/types.h>  // For stat().
#include <sys/stat.h>   // For stat().
//
//#include <cassert>
//
//
//#include "vtkTransformFilter.h"
#include "vtkIdTypeArray.h"
#include "vtkCellArray.h"
#include "vtkFloatArray.h"
//#include "vtkPolyDataWriter.h"
#include "vtkErrorCode.h"
#include "vtkPLYReader.h"
//#include "vtkOBJReader.h"
//#include "vtkSTLReader.h"
//#include "vtkPolyDataReader.h"
//#include "vtkSimplePointsReader.h"
#include "vtkPolyDataNormals.h"
#include "vtkCleanPolyData.h"
#include "vtkKdTreePointLocator.h"
#include "vtkPointLocator.h"
#include "vtkMath.h"
#include "vtkPointData.h"
//#include "vtkTriangle.h"
#include <vtkVersion.h>
#include <vtkUnsignedCharArray.h>
#include <vtkNew.h>
#include <vtkCellArrayIterator.h> 
#include <vtkSmartPointer.h>   
#include "vtkVertex.h"
#include <vtkTriangle.h>
#include <vtkDelaunay2D.h>
#include <vtkDelaunay3D.h>
#include <vtkDataSetSurfaceFilter.h>
#include <vtkPoints.h>
#include <vtkRenderer.h>
#include <vtkRenderWindow.h>
#include <vtkAutoInit.h>
#include <vtkPolyDataMapper.h>
#include <vtkRenderWindowInteractor.h>  
#include <vtkPolyData.h>
#include <vtkActor.h>
#include <vtkProperty.h>       
#include <vtkTransformFilter.h>
#include <vtkPLYWriter.h>

//#include <vtkPoissonReconstruction.h>




void ReLOC::GetCentroid(vtkPolyData *polyData, float centroid[3])
{
	double centroid_double[] = {0.0, 0.0, 0.0};
	float* ptrPoints = (float*)(polyData->GetPoints()->GetVoidPointer(0));
	int nPoints = polyData->GetNumberOfPoints();
	for(int po=0; po<nPoints; po++)
	{
		centroid_double[0] += *ptrPoints;
		ptrPoints++;
		centroid_double[1] += *ptrPoints;
		ptrPoints++;
		centroid_double[2] += *ptrPoints;
		ptrPoints++;
	}
	centroid[0] = (float)(centroid_double[0]/nPoints);
	centroid[1] = (float)(centroid_double[1]/nPoints);
	centroid[2] = (float)(centroid_double[2]/nPoints);
}


void ReLOC::GetCentroids_cMeshes(vtkPolyDataCollection* coll, std::vector<float> &vCentroids)
{
	vCentroids.resize(coll->GetNumberOfItems()*3);
	coll->InitTraversal();
	vtkPolyData* poly;
	for(int po=0; po<coll->GetNumberOfItems(); po++)
	{
		poly = coll->GetNextItem();
		GetCentroid(poly, &(vCentroids[3*po]));
	}
}


void ReLOC::GetBBox_StdDev_Clouds(vtkPolyDataCollection* cMeshes, std::vector<double> & vBBoxes, const std::vector<float> &vCentroids, const float sigmaFactor)
{
	vBBoxes.resize(cMeshes->GetNumberOfItems()*6);
	int me=0;
	cMeshes->InitTraversal();
	vtkPolyData* poly;
	while( (poly = cMeshes->GetNextItem()) )
	{
		GetBBox_StdDev_Cloud(poly, &vBBoxes[me*6], &vCentroids[me*3], sigmaFactor);
		me++;
	}
}

void ReLOC::GetBBox_StdDev_Cloud(vtkPolyData* cloud, double* bbox, const float* centroid, const float sigmaFactor)
{
	float* ptrPoints = GetPolyDataPointsPointer( cloud );
	vtkIdType nPoints = cloud->GetNumberOfPoints();
	vector<double> vXs(nPoints);
	vector<double> vYs(nPoints);
	vector<double> vZs(nPoints);
	double* ptrXs = &vXs[0];
	double* ptrYs = &vYs[0];
	double* ptrZs = &vZs[0];
	for(vtkIdType po=0; po<nPoints; po++)
	{
		*ptrXs++ = *ptrPoints++;
		*ptrYs++ = *ptrPoints++;
		*ptrZs++ = *ptrPoints++;
	}

	//find sigma for each dimension
	double sigma_X = StdDev(vXs, (double)centroid[0], 0.0);
	double sigma_Y = StdDev(vYs, (double)centroid[1], 0.0);
	double sigma_Z = StdDev(vZs, (double)centroid[2], 0.0);

	bbox[0] = centroid[0] - sigma_X * sigmaFactor;
	bbox[1] = centroid[0] + sigma_X * sigmaFactor;
	bbox[2] = centroid[1] - sigma_Y * sigmaFactor;
	bbox[3] = centroid[1] + sigma_Y * sigmaFactor;
	bbox[4] = centroid[2] - sigma_Z * sigmaFactor;
	bbox[5] = centroid[2] + sigma_Z * sigmaFactor;
}

float* ReLOC::GetPolyDataPointsPointer(vtkPolyData* polyData, const unsigned int iPoint)
{
	vtkPoints* Array = polyData->GetPoints();

	if(Array->GetNumberOfPoints() == 0 )
		return NULL;
	else
		return (float*)(Array->GetVoidPointer(iPoint*3));
}



double ReLOC::calcDistance2BetweenPoints(float* points1, float* points2, int nPoints)
{
	double rmse = 0;
	float* ptrPoints1 = points1;
	float* ptrPoints2 = points2;
	for(int po=0; po<nPoints; po++)
	{
		rmse += EuclideanDistance2_3D(ptrPoints1, ptrPoints2);
		ptrPoints1 += 3;
		ptrPoints2 += 3;
	}

	return rmse;
}



vtkPolyData* ReLOC::CreatePolyData(vtkPolyData* polyData, vtkIdType* pointIds, vtkIdType nPointIds, const bool insertNormals, const bool insertColors, const bool insertTriangles)
{
	vtkPolyData* poly = vtkPolyData::New();

	// 使用 vector 替代原始数组，更安全
	std::vector<vtkIdType> newPointsPos(polyData->GetNumberOfPoints(), -1);

	// 插入点 - 使用新的API
	vtkNew<vtkPoints> points;
	points->SetNumberOfPoints(nPointIds);

	for (vtkIdType po = 0; po < nPointIds; po++)
	{
		double point[3];
		polyData->GetPoint(pointIds[po], point);
		points->SetPoint(po, point);
		newPointsPos[pointIds[po]] = po;
	}
	poly->SetPoints(points);

	// 插入点法线
	if (insertNormals)
	{
		vtkFloatArray* polyDataNormals = vtkFloatArray::SafeDownCast(
			polyData->GetPointData()->GetNormals());

		if (polyDataNormals != nullptr)
		{
			vtkNew<vtkFloatArray> normals;
			normals->SetNumberOfComponents(3);
			normals->SetNumberOfTuples(nPointIds);
			normals->SetName("Normals");

			for (vtkIdType i = 0; i < nPointIds; i++)
			{
				double normal[3];
				polyDataNormals->GetTuple(pointIds[i], normal);
				normals->SetTuple(i, normal);
			}
			poly->GetPointData()->SetNormals(normals);
		}
	}

	// 插入点颜色
	if (insertColors)
	{
		vtkUnsignedCharArray* polyDataColors = vtkUnsignedCharArray::SafeDownCast(
			polyData->GetPointData()->GetScalars());

		// 检查是否是颜色数据（3分量unsigned char）
		if (polyDataColors != nullptr && polyDataColors->GetNumberOfComponents() == 3)
		{
			vtkNew<vtkUnsignedCharArray> colors;
			colors->SetNumberOfComponents(3);
			colors->SetNumberOfTuples(nPointIds);
			colors->SetName("Colors");

			for (vtkIdType i = 0; i < nPointIds; i++)
			{
				unsigned char color[3];
				polyDataColors->GetTypedTuple(pointIds[i], color);
				colors->SetTypedTuple(i, color);
			}
			poly->GetPointData()->SetScalars(colors);
		}
	}

	// 插入三角形 - 使用VTK 9.2的新迭代API
	if (insertTriangles)
	{
		vtkCellArray* oldPolys = polyData->GetPolys();
		if (oldPolys && oldPolys->GetNumberOfCells() > 0)
		{
			vtkNew<vtkCellArray> newCellArray;

			// 使用新的迭代方式
			auto iter = vtk::TakeSmartPointer(oldPolys->NewIterator());
			for (iter->GoToFirstCell(); !iter->IsDoneWithTraversal(); iter->GoToNextCell())
			{
				vtkIdType npts;
				const vtkIdType* pts;
				iter->GetCurrentCell(npts, pts);

				if (npts == 3) // 只处理三角形
				{
					// 检查所有顶点是否有效
					bool allValid = true;
					vtkIdType newPts[3];

					for (int i = 0; i < 3; i++)
					{
						if (newPointsPos[pts[i]] == -1)
						{
							allValid = false;
							break;
						}
						newPts[i] = newPointsPos[pts[i]];
					}

					if (allValid)
					{
						newCellArray->InsertNextCell(3, newPts);
					}
				}
			}

			poly->SetPolys(newCellArray);
		}
	}
	return poly;
}


float* ReLOC::AllocatePoints(vtkPolyData *polyData, vtkIdType nPoints)
{
	vtkFloatArray* floatArray = vtkFloatArray::New();
	floatArray->SetNumberOfComponents(3);
	floatArray->SetNumberOfTuples(nPoints);

	vtkPoints* points3D = vtkPoints::New();
	points3D->SetData(floatArray);

	polyData->SetPoints(points3D);

	floatArray->Delete();
	points3D->Delete();

	return (float*)(polyData->GetPoints()->GetVoidPointer(0));

}

float* ReLOC::GetPolyDataPointNormalsPointer(vtkPolyData* polyData, const unsigned int iNormal)
{
	vtkDataArray* Array = polyData->GetPointData()->GetNormals();

	if(Array == NULL)
		return NULL;
	else
		return (float*)(Array->GetVoidPointer(iNormal*3));
}


float* ReLOC::AllocateNormals(vtkPolyData *polyData)
{

	vtkFloatArray* normals = vtkFloatArray::New();
	normals->SetNumberOfComponents( 3 );
	normals->SetNumberOfTuples( polyData->GetNumberOfPoints() );
	normals->SetName("Normals");
	polyData->GetPointData()->SetNormals(normals);
	normals->Delete();
	return (float *)(polyData->GetPointData()->GetNormals()->GetVoidPointer(0));
}

unsigned char* ReLOC::GetPolyDataColorsPointer(vtkPolyData* polyData, const unsigned int iColor)
{
	vtkDataArray* Array = polyData->GetPointData()->GetArray("RGB");

	if(Array == NULL)
		return NULL;
	else
		return (unsigned char*)(Array->GetVoidPointer(iColor*3));
}

unsigned char* ReLOC::AllocateColors(vtkPolyData *polyData, unsigned char* color, bool* mask)
{
	vtkUnsignedCharArray* colorArray = vtkUnsignedCharArray::New();
	colorArray->SetNumberOfComponents( 3 );
	colorArray->SetName("RGB");
	colorArray->SetNumberOfTuples( polyData->GetNumberOfPoints() );
	if(color)
	{
		unsigned char* ptrColors = (unsigned char *)(colorArray->GetVoidPointer(0));
		unsigned char noColor[3] = {200, 200, 200};
		for(int co=0; co<polyData->GetNumberOfPoints(); co++)
		{
			if(mask && !mask[co])
			{
				memcpy(ptrColors, noColor, sizeof(unsigned char)*3);
			}
			else
			{
				memcpy(ptrColors, color, sizeof(unsigned char)*3);
			}
			ptrColors+=3;
		}
	}
	polyData->GetPointData()->AddArray(colorArray);
	polyData->GetPointData()->SetActiveScalars("RGB");
	colorArray->Delete();
	return (unsigned char *)(polyData->GetPointData()->GetScalars("RGB")->GetVoidPointer(0));
}


vtkIdType* ReLOC::AllocateTriangles(vtkPolyData* polyData, const vtkIdType nTriangles)
{
	vtkNew<vtkCellArray> trianglesCellArray;

	// 创建idType数组
	vtkNew<vtkIdTypeArray> idTypeArray;
	idTypeArray->SetNumberOfComponents(1);
	idTypeArray->SetNumberOfValues(nTriangles * 4); // 每个三角形：3个点+1个计数


	trianglesCellArray->SetCells(nTriangles, idTypeArray);
	polyData->SetPolys(trianglesCellArray);


	return idTypeArray->GetPointer(0);
}


vtkPolyData* ReLOC::CreatePolyData(const float* points, const vtkIdType nPoints,
	const unsigned char* colors, const vtkIdType* triangles,
	const vtkIdType nTriangles)
{
	vtkPolyData* polyData = vtkPolyData::New();

	// 插入点 - 使用现代API
	vtkNew<vtkPoints> vtkPoints;
	vtkPoints->SetNumberOfPoints(nPoints);

	for (vtkIdType i = 0; i < nPoints; i++)
	{
		vtkPoints->SetPoint(i, points[i * 3], points[i * 3 + 1], points[i * 3 + 2]);
	}
	polyData->SetPoints(vtkPoints);

	// 插入颜色
	if (colors)
	{
		vtkNew<vtkUnsignedCharArray> colorArray;
		colorArray->SetNumberOfComponents(3);
		colorArray->SetNumberOfTuples(nPoints);
		colorArray->SetName("RGB");

		for (vtkIdType i = 0; i < nPoints; i++)
		{
			unsigned char rgb[3] = { colors[i * 3], colors[i * 3 + 1], colors[i * 3 + 2] };
			colorArray->SetTypedTuple(i, rgb);
		}
		polyData->GetPointData()->SetScalars(colorArray);
	}

	// 插入三角形
	if (triangles && nTriangles > 0)
	{
		vtkNew<vtkCellArray> trianglesCellArray;
		trianglesCellArray->AllocateEstimate(nTriangles, 3);

		for (vtkIdType tr = 0; tr < nTriangles; tr++)
		{
			vtkIdType pts[3] = {
				triangles[tr * 3],
				triangles[tr * 3 + 1],
				triangles[tr * 3 + 2]
			};
			trianglesCellArray->InsertNextCell(3, pts);
		}

		polyData->SetPolys(trianglesCellArray);
	}

	return polyData;
}

void ReLOC::Translate(float* points, int nPoints, const float point[3])
{
	float* ptrPoints = points;
	for(int po=0; po<nPoints; po++)
	{
		*ptrPoints += point[0];
		ptrPoints++;
		*ptrPoints += point[1];
		ptrPoints++;
		*ptrPoints += point[2];
		ptrPoints++;
	}
}



void ReLOC::ApplyTransform(float* points, int nPoints, const double* matrTransf)
{
	float* ptrPoints = points;
	float pointIn[4];
	float pointOut[4];
	pointIn[3] = 1;
	for(int po=0; po<nPoints; po++)
	{
		memcpy(pointIn, ptrPoints, sizeof(float)*3);
		vtkMatrix4x4::MultiplyPoint(matrTransf, pointIn, pointOut);
		memcpy(ptrPoints, pointOut, sizeof(float)*3);
		ptrPoints+=3;
	}
}


void ReLOC::GetCentroid(float* points, int nPoints, float centroid[3])
{
	double centroid_double[] = {0.0, 0.0, 0.0};
	float* ptrPoints = points;
	for(int po=0; po<nPoints; po++)
	{
		centroid_double[0] += *ptrPoints;
		ptrPoints++;
		centroid_double[1] += *ptrPoints;
		ptrPoints++;
		centroid_double[2] += *ptrPoints;
		ptrPoints++;
	}
	centroid[0] = (float)(centroid_double[0]/nPoints);
	centroid[1] = (float)(centroid_double[1]/nPoints);
	centroid[2] = (float)(centroid_double[2]/nPoints);
}




ReLOC::KdTree::KdTree(const bool useTrueKdTree)
{
	if(useTrueKdTree)
	{
		m_kdTree = vtkKdTreePointLocator::New();
	}
	else
	{
		m_kdTree = vtkPointLocator::New();
	}
	m_pointsList = vtkIdList::New();
}


ReLOC::KdTree::KdTree(vtkPolyData* polyData, const bool useTrueKdTree)
{
	if(useTrueKdTree)
	{
		m_kdTree = vtkKdTreePointLocator::New();
	}
	else
	{
		m_kdTree = vtkPointLocator::New();
	}
	m_pointsList = vtkIdList::New();
	SetPolyData(polyData);
}

void ReLOC::KdTree::SetPolyData(vtkPolyData* polyData)
{
	m_polyData = polyData;
	m_kdTree->SetDataSet(polyData);
	m_kdTree->Update();
}

ReLOC::KdTree::~KdTree()
{
	m_kdTree->Delete();
	m_pointsList->Delete();

}


vtkIdList* ReLOC::KdTree::FindPointsWithinRadius(const float* const point, float radius )
{
	const double p[3] = {point[0], point[1], point[2]};
	m_kdTree->FindPointsWithinRadius(radius, p, m_pointsList);
	return m_pointsList;
}

vtkIdList* ReLOC::KdTree::FindPointsWithinRadius(const int pointIndex, float radius )
{
	float* point = (float*)(m_polyData->GetPoints()->GetVoidPointer(pointIndex*3));
	const double p[3] = {point[0], point[1], point[2]};
	m_kdTree->FindPointsWithinRadius(radius, p, m_pointsList);
	return m_pointsList;
}

vtkIdList* ReLOC::KdTree::FindPointsWithinRadius_tbb(const int pointIndex, float radius)
{
	float* point = (float*)(m_polyData->GetPoints()->GetVoidPointer(pointIndex * 3));
	const double p[3] = { point[0], point[1], point[2] };

	vtkIdList* pointsList;
	pointsList = vtkIdList::New();

	m_kdTree->FindPointsWithinRadius(radius, p, pointsList);

	return pointsList;
}

vtkIdList* ReLOC::KdTree::FindPointsWithinRadius(const double* point, double radius )
{
	const double p[3] = {point[0], point[1], point[2]};

	m_kdTree->FindPointsWithinRadius(radius, p, m_pointsList);
	return m_pointsList;
}

int ReLOC::KdTree::FindNearestPoint(double* point)
{
	return m_kdTree->FindClosestPoint(point);
}

int ReLOC::KdTree::FindNearestPoint(float* point)
{
	const double p[3] = {point[0], point[1], point[2]};
	return m_kdTree->FindClosestPoint(p);
}

int ReLOC::KdTree::FindNearestPoint(const int pointIndex)
{
	float* point = (float*)(m_polyData->GetPoints()->GetVoidPointer(pointIndex*3));
	const double p[3] = {point[0], point[1], point[2]};
	return m_kdTree->FindClosestPoint(p);
}

int ReLOC::KdTree::FindNearestPointWithinRadius(double* point, double radius, double & dist)
{
	return m_kdTree->FindClosestPointWithinRadius(radius, point, dist);
}

int ReLOC::KdTree::FindNearestPointWithinRadius(float* point, float radius, double & dist)
{
	double doublePoint[] = {point[0],point[1],point[2]};
	return m_kdTree->FindClosestPointWithinRadius(radius, doublePoint, dist);
}

int ReLOC::KdTree::FindNearestPointWithinRadius(const int pointIndex, float radius, double & dist)
{
	float* point = (float*)(m_polyData->GetPoints()->GetVoidPointer(pointIndex*3));
	double doublePoint[] = {point[0],point[1],point[2]};
	return m_kdTree->FindClosestPointWithinRadius(radius, doublePoint, dist);
}


double ReLOC::KdTree::FindNearestPoint(double* point, int &nearestPointId)
{
	nearestPointId = m_kdTree->FindClosestPoint(point);
	double nearestPoint[3];
	m_polyData->GetPoint(nearestPointId, nearestPoint);
	return sqrt(vtkMath::Distance2BetweenPoints(nearestPoint, point));
}

double ReLOC::KdTree::FindNearestPoint(float* point, int &nearestPointId)
{
	const double p[3] = {point[0], point[1], point[2]};
	nearestPointId = m_kdTree->FindClosestPoint(p);
	float* nearestPoint = GetPolyDataPointsPointer(m_polyData, nearestPointId);
	return sqrt(vtkMath::Distance2BetweenPoints(nearestPoint, point));
}

double ReLOC::KdTree::FindNearestPoint(const int pointIndex, int &nearestPointId)
{
	float* point = (float*)(m_polyData->GetPoints()->GetVoidPointer(pointIndex*3));
	const double p[3] = {point[0], point[1], point[2]};
	nearestPointId = m_kdTree->FindClosestPoint(p);
	float* nearestPoint = GetPolyDataPointsPointer(m_polyData, nearestPointId);
	return sqrt(vtkMath::Distance2BetweenPoints(nearestPoint, point));
}

vtkIdList* ReLOC::KdTree::FindNearestNPoints(int n, const double* point)
{
	const double p[3] = {point[0], point[1], point[2]};
	m_kdTree->FindClosestNPoints(n, p, m_pointsList);
	return m_pointsList;
}

vtkIdList* ReLOC::KdTree::FindNearestNPoints(int n, const float* point)
{
	const double p[3] = {point[0], point[1], point[2]};
	m_kdTree->FindClosestNPoints(n, p, m_pointsList);
	return m_pointsList;
}

vtkIdList* ReLOC::KdTree::FindNearestNPoints(int n, const int pointIndex)
{
	float* point = (float*)(m_polyData->GetPoints()->GetVoidPointer(pointIndex*3));
	const double p[3] = {point[0], point[1], point[2]};

	m_kdTree->FindClosestNPoints(n, p, m_pointsList);
	return m_pointsList;
}


std::string ReLOC::ChangeExtension(const std::string &filename, const std::string &newExt)
{
	string strTemp = filename;
	size_t dotPos = strTemp.find_last_of(".");
	if(dotPos == std::string::npos)
	{
		strTemp = strTemp + "." + newExt;
	}
	else
	{
		strTemp.replace(dotPos+1, strTemp.size(), newExt);
	}
	return strTemp;
}


bool ReLOC::ExistsDir(const string &directory)
{
	if ( _access( directory.c_str(), 0 ) == 0 )
    {
        struct stat status;
        stat( directory.c_str(), &status );

        if ( status.st_mode & S_IFDIR )
        {
            return true;
        }

		//The path you entered is a file.
		return false;
    }

	return false;
}

void ReLOC::CreateDir(const string &directory)
{
	#ifdef WIN32
		CreateDirectory(directory.c_str(), NULL);
	#elif defined (__GNUC__)
	/*  read/write/exe for owner
        read/exe for group owner
        read for other              */
        mkdir(directory.c_str(), S_IRWXU | S_IRGRP | S_IXGRP | S_IROTH);
	#elif 
		#ifndef (BOOST_IS_NOT_INCLUDED)
        create_directory(path(directory.c_str()));
		#endif
	#endif
}

void ReLOC::CreateFullPath(const string &directory)
{
	string strDirectory = directory;
	if( (strDirectory[strDirectory.size()-1] != ':') && (!ExistsDir(directory)) )
	{
		string subDir = GetPathDir(directory);
		CreateFullPath(subDir.c_str());
		CreateDir(directory);
	}
}

string ReLOC::GetPathDir(const string &filename)
{
	string strFinal = filename;
	size_t posSlash = strFinal.rfind('/');
	size_t posBackSlash = strFinal.rfind('\\');
	if( (posSlash == string::npos) && (posBackSlash == string::npos) )
	{
		return ".";
	}

	if (posSlash == string::npos)
	{
		return strFinal.substr(0, posBackSlash);
	}

	if (posBackSlash == string::npos)
	{
		return strFinal.substr(0, posSlash);
	}

	return strFinal.substr(0, (posSlash > posBackSlash)?posSlash:posBackSlash);

}


bool ReLOC::FindFilesStartWith(const std::string & path, const std::string & startingString, std::vector<std::string> & foundFiles, bool getOnlyFileName, const int nMaxItems )
{
	foundFiles.clear();

#ifdef _MSC_VER
	// Required structs for searching for files and directories
	WIN32_FIND_DATA FindFileData;
	HANDLE hFind = INVALID_HANDLE_VALUE;

	// Build the file search string...
	char searchDir[2048] = {0};
	char fullpath[2048] = {0};

	// ...if it already is a path that ends with \ or /, add '*'...
	if(path.at(path.length() - 1) == '\\' || path.at(path.length() - 1) == '/')
	{
		_snprintf(searchDir, 2047, "%s*", path.c_str());
		_snprintf(fullpath, 2047, "%s", path.c_str()); // just copy path
	}
	// ...otherwise, add '\*' to the end of the path.
	else
	{
		_snprintf(searchDir, 2047, "%s/*", path.c_str());
		_snprintf(fullpath, 2047, "%s/", path.c_str()); // copy path and add slash (required when building filenames)
	}

	// Find the first file in the directory.
	hFind = FindFirstFile(searchDir, &FindFileData);

	// If there is no file, return
	if (hFind == INVALID_HANDLE_VALUE)
	{
		return false;
	}

	// loop
	do
	{
		// Skip ".", ".." and all directories
		if(FindFileData.dwFileAttributes == FILE_ATTRIBUTE_DIRECTORY || strcmp(FindFileData.cFileName, ".") == 0 || strcmp(FindFileData.cFileName, "..") == 0)
		{
			continue;
		}

		// Store filename into the vector if it starts with the given string
		if(startingString.size() > 0)
		{
			if(std::string(FindFileData.cFileName).find(startingString) == 0)
			{
				if(getOnlyFileName)
				{
					foundFiles.push_back(FindFileData.cFileName);
				}
				else
				{
					// File found: create a path to the file
					char filePath[2048] = {0};
					_snprintf(filePath, 2047, "%s%s", fullpath, FindFileData.cFileName);
					// Add it to vector of files found
					foundFiles.push_back(filePath);
				}
			}
		}
		else // Always store filename if a starting string has not been provided
		{
			if(getOnlyFileName)
			{
				foundFiles.push_back(FindFileData.cFileName);
			}
			else
			{
				// File found: create a path to the file
				char filePath[2048] = {0};
				_snprintf(filePath, 2047, "%s%s", fullpath, FindFileData.cFileName);
				// Add it to vector of files found
				foundFiles.push_back(filePath);
			}
		}
	}
	// Loop while we find more files
	while(FindNextFile(hFind, &FindFileData) != 0);

	// Release
	FindClose(hFind);

	sort(foundFiles.begin(), foundFiles.end(), StringCompare_Smart_Incr());

	foundFiles.resize( Min(nMaxItems, (int)foundFiles.size() ) );

	return true;
#else // not _MSC_VER
    DIR* directory = opendir(path.c_str());
    if(directory)
    {
        string parent(path);
        if(parent[parent.length()-1] != '/')
            parent.append("/");

        struct dirent dirEntry;
        struct dirent* res = &dirEntry;
        while((readdir_r(directory, &dirEntry, &res) == 0) && (res)) // thread-safe
            if((dirEntry.d_type == DT_REG) &&
                    (strncmp(dirEntry.d_name, startingString.c_str(), startingString.length()) == 0) &&
                    (strcmp(dirEntry.d_name, ".") != 0) &&
                    (strcmp(dirEntry.d_name, "..") != 0))
			if(getOnlyFileName)
			{
				foundFiles.push_back(dirEntry.d_name);
			}
			else
			{
                foundFiles.push_back(parent + dirEntry.d_name);
			}
        closedir(directory);

		sort(foundFiles.begin(), foundFiles.end(), StringCompare_Smart_Incr());

		foundFiles.resize( Min(nMaxItems, (int)foundFiles.size() ) );

        return true;
    }

    return false;
#endif // _MSC_VER
}


int ReLOC::GetBoundaryPoints(vtkPolyData* polydata, bool*& boundaryPointsIds)
{
	vtkIdType numPoints = polydata->GetNumberOfPoints();
	boundaryPointsIds = new bool[numPoints];
	for (vtkIdType po = 0; po < numPoints; po++)
	{
		boundaryPointsIds[po] = false;
	}

	// 使用新的迭代API替代GetPointer()
	vtkCellArray* polys = polydata->GetPolys();
	if (!polys)
	{
		return numPoints; // 没有多边形数据
	}

	vtkNew<vtkIdList> idList;
	polydata->BuildLinks();

	// 使用新的迭代方式遍历所有多边形
	vtkIdType npts;
	const vtkIdType* pts;

	for (auto iter = vtk::TakeSmartPointer(polys->NewIterator());
		!iter->IsDoneWithTraversal();
		iter->GoToNextCell())
	{
		iter->GetCurrentCell(npts, pts);

		// 遍历多边形的每条边
		for (vtkIdType ve = 0; ve < npts; ve++)
		{
			vtkIdType ve1 = pts[ve];
			vtkIdType ve2 = pts[(ve + 1) % npts];

			polydata->GetCellEdgeNeighbors(-1, ve1, ve2, idList); // 使用-1表示不指定单元格

			if (idList->GetNumberOfIds() < 1)
			{
				assert(ve1 >= 0 && ve1 < numPoints);
				assert(ve2 >= 0 && ve2 < numPoints);
				boundaryPointsIds[ve1] = true;
				boundaryPointsIds[ve2] = true;
			}
		}
	}

	return numPoints;
}

void ReLOC::PopulateKdTree_NaiveSampling(vtkPolyData* cloud, const float samplingPerc, KdTree &kdTree)
{
	vtkPolyData* sampledCloud = CreatePolyData_NaiveSampling(cloud, samplingPerc);

	kdTree.SetPolyData(sampledCloud);

	sampledCloud->Delete();
}

vtkPolyData* ReLOC::CreatePolyData_NaiveSampling(vtkPolyData* cloud, const float samplingPerc)
{
	float samplingIncr = 1.0f/samplingPerc;

	int nPoints = cloud->GetNumberOfPoints();

	vtkIdType* pointIds = new vtkIdType[nPoints];
	vtkIdType* ptrpointIds = pointIds;
	vtkIdType nPointIds = 0;
	for(float ne = 0.0f; ne < (float)nPoints; ne+= samplingIncr)
	{
		*ptrpointIds = (vtkIdType)ne;
		++ptrpointIds;

		nPointIds++;
	}

	vtkPolyData* sampledCloud = CreatePolyData(cloud, pointIds, nPointIds, false, false, false);
	
	delete[] pointIds;

	return sampledCloud;
}



void ReLOC::RandomOrthogonalAxis(float* axis, float* randOrthoAxis)
{
	if(!AreEqual(axis[2], 0.0f))
	{
		randOrthoAxis[0] = ((float)rand()/(float)RAND_MAX)*2.0 - 1.0;
		randOrthoAxis[1] = ((float)rand()/(float)RAND_MAX)*2.0 - 1.0;
		randOrthoAxis[2] = - (axis[0]*randOrthoAxis[0] + axis[1]*randOrthoAxis[1]) / axis[2];
	}
	else if(!AreEqual(axis[1], 0.0f))
	{
		randOrthoAxis[0] = ((float)rand()/(float)RAND_MAX)*2.0 - 1.0;
		randOrthoAxis[2] = ((float)rand()/(float)RAND_MAX)*2.0 - 1.0;
		randOrthoAxis[1] = - (axis[0]*randOrthoAxis[0] + axis[2]*randOrthoAxis[2]) / axis[1];
	}
	else if(!AreEqual(axis[0], 0.0f))
	{
		randOrthoAxis[1] = ((float)rand()/(float)RAND_MAX)*2.0 - 1.0;
		randOrthoAxis[2] = ((float)rand()/(float)RAND_MAX)*2.0 - 1.0;
		randOrthoAxis[0] = - (axis[1]*randOrthoAxis[1] + axis[2]*randOrthoAxis[2]) / axis[0];
	}

	vtkMath::Normalize(randOrthoAxis);

	// check if the computed x axis is orthogonal to the normal
	assert(AreEqual(randOrthoAxis[0]*axis[0] + randOrthoAxis[1]*axis[1] + randOrthoAxis[2]*axis[2], 0.0f, 1E-6f));

}


void ReLOC::DirectedOrthogonalAxis(float* axis, float* axisOrigin, float* point, float* directedOrthoAxis)
{
	float projection[3];
	ProjectPointOnPlane(point, axisOrigin, axis, projection);
	directedOrthoAxis[0] = projection[0] - axisOrigin[0];
	directedOrthoAxis[1] = projection[1] - axisOrigin[1];
	directedOrthoAxis[2] = projection[2] - axisOrigin[2];

	vtkMath::Normalize(directedOrthoAxis);

	// check if the computed x axis is orthogonal to the normal
	assert(AreEqual((float)(directedOrthoAxis[0]*axis[0] + directedOrthoAxis[1]*axis[1] + directedOrthoAxis[2]*axis[2]), 0.0f, 2E-3f));

}

void ReLOC::ProjectPointOnPlane(float* x, float* origin, float* normal, float* xproj)
{
	float t, xo[3];

	xo[0] = x[0] - origin[0];
	xo[1] = x[1] - origin[1];
	xo[2] = x[2] - origin[2];

	t = Dot3D(normal,xo);

	xproj[0] = x[0] - t * normal[0];
	xproj[1] = x[1] - t * normal[1];
	xproj[2] = x[2] - t * normal[2];
}

float ReLOC::Dot3D(const float pt1[3], const float pt2[3])
{
    return (pt1[0]*pt2[0] + pt1[1]*pt2[1] + pt1[2]*pt2[2]);
}


void ReLOC::CalcAllViewPairs(std::vector<std::pair<int, int> > &vMatchPairs, int nElements)
{

	int nPairs = (int)( (nElements) * ((nElements-1)/2.0) );

	vMatchPairs.resize(nPairs);

	std::vector<std::pair<int, int> >::iterator itPa = vMatchPairs.begin();
	for(int i=0; i<nElements-1; i++)
	{
		for(int j=i+1; j<nElements; j++)
		{
			itPa->first = i;
			itPa->second = j;
			itPa++;
		}
	}
}


vtkTransform* ReLOC::Duplicate(vtkTransform* source)
{
	if(!source)
		return NULL;

	vtkTransform* transf = vtkTransform::New();
	transf->DeepCopy(source);
	return transf;
}

void ReLOC::DeleteTransforms(std::vector<vtkTransform*> &transforms)
{
	for(size_t tr=0; tr<transforms.size(); tr++)
	{
		if(transforms[tr])
		{
			transforms[tr]->Delete();
			transforms[tr] = NULL;
		}
	}
}


double ReLOC::ComputeMeshResolution(vtkPolyDataCollection* polyDataCollection)
{
	double meshRes = 0;

	vtkPolyData* poly;
	polyDataCollection->InitTraversal();
	int n=0;
	while( (poly = polyDataCollection->GetNextItem()) )
	{
		
		meshRes += ComputeMeshResolution(poly); 
		n++;
	}
	meshRes /= (double)polyDataCollection->GetNumberOfItems();

	return meshRes;
}


double ReLOC::ComputeMeshResolution(vtkPolyData* cloud)
{
	
	double meshResolution = 0;
	int numdistances = 0;

	if (cloud == nullptr)
		return 0.0;

	vtkCellArray* polys = cloud->GetPolys();

	if (polys == nullptr || polys->GetNumberOfCells() == 0)
		return 0.0;


	vtkNew<vtkIdTypeArray> legacyArray;
	polys->ExportLegacyFormat(legacyArray);

	vtkIdType* ptrCellIds = legacyArray->GetPointer(0);
	vtkIdType totalValues = legacyArray->GetNumberOfValues();
	vtkIdType index = 0;


	while (index < totalValues)
	{
		vtkIdType nEdges = ptrCellIds[index++];

		for (vtkIdType ed = 0; ed < nEdges; ed++)
		{
			vtkIdType firstVer = ptrCellIds[index + ed];
			vtkIdType secondVer = ptrCellIds[index + ((ed + 1) % nEdges)];

			double firstPoint[3], secondPoint[3];
			cloud->GetPoint(firstVer, firstPoint);
			cloud->GetPoint(secondVer, secondPoint);

			meshResolution += EuclideanDistance_3D(firstPoint, secondPoint);
			numdistances++;
		}
		index += nEdges;
	}

	if (numdistances != 0)
	{
		meshResolution /= numdistances;
	}

	return meshResolution;
}

//自行增加的计算poly cell的函数
// 为点云创建简单网格的辅助函数
void ReLOC::CreateSimpleMeshForPointCloud(vtkPolyData* cloud)
{
	if (cloud->GetNumberOfPoints() < 3)
		return;

	// 创建单元格数组
	vtkNew<vtkCellArray> triangles;

	// 创建简单的三角形网格：每三个点组成一个三角形
	vtkIdType numPoints = cloud->GetNumberOfPoints();
	vtkIdType numTriangles = numPoints / 3;

	for (vtkIdType i = 0; i < numTriangles; i++)
	{
		vtkNew<vtkTriangle> triangle;
		triangle->GetPointIds()->SetId(0, i * 3);
		triangle->GetPointIds()->SetId(1, i * 3 + 1);
		triangle->GetPointIds()->SetId(2, i * 3 + 2);

		triangles->InsertNextCell(triangle);
	}

	// 如果有剩余的点，创建最后一个三角形
	if (numPoints % 3 != 0 && numPoints >= 3)
	{
		vtkNew<vtkTriangle> triangle;
		triangle->GetPointIds()->SetId(0, numPoints - 3);
		triangle->GetPointIds()->SetId(1, numPoints - 2);
		triangle->GetPointIds()->SetId(2, numPoints - 1);

		triangles->InsertNextCell(triangle);
	}

	// 设置到polyData中
	cloud->SetPolys(triangles);

	//std::cout << "为点云创建了 " << triangles->GetNumberOfCells() << " 个三角形单元" << std::endl;
}

vtkPolyDataCollection* ReLOC::ReadMeshes(const string &meshesPath, const string meshExt)
{
	vector<string> vAbsMeshFileNames;
	FindFilesEndWith(meshesPath, meshExt, vAbsMeshFileNames, false);
	return ReadMeshes(vAbsMeshFileNames);
}

vtkPolyDataCollection* ReLOC::ReadMeshes(const vector<string> &vAbsMeshFileNames)
{
	vtkPolyDataCollection* meshes;

	//load meshes in ply format
	cout << "Loading clouds in ply format...";
	meshes = LoadPolyData(vAbsMeshFileNames);


	if(!meshes)
	{
		throw runtime_error("ERROR: Impossible to load ply files"); 
	}


	Preprocessing(meshes);


	return meshes;
}


bool ReLOC::FindFilesEndWith(const std::string & path, const std::string & endingString, std::vector<std::string> & foundFiles, bool getOnlyFileName, const int nMaxItems )
{
	foundFiles.clear();

#ifdef _MSC_VER
	// Required structs for searching for files and directories
	WIN32_FIND_DATA FindFileData;
	HANDLE hFind = INVALID_HANDLE_VALUE;

	// Build the file search string...
	char searchDir[2048] = {0};
	char fullpath[2048] = {0};

	// ...if it already is a path that ends with \ or /, add '*'...
	if(path.at(path.length() - 1) == '\\' || path.at(path.length() - 1) == '/')
	{
		_snprintf(searchDir, 2047, "%s*", path.c_str());
		_snprintf(fullpath, 2047, "%s", path.c_str()); // just copy path
	}
	// ...otherwise, add '\*' to the end of the path.
	else
	{
		_snprintf(searchDir, 2047, "%s/*", path.c_str());
		_snprintf(fullpath, 2047, "%s/", path.c_str()); // copy path and add slash (required when building filenames)
	}

	// Find the first file in the directory.
	hFind = FindFirstFile(searchDir, &FindFileData);

	// If there is no file, return
	if (hFind == INVALID_HANDLE_VALUE)
	{
		return false;
	}

	// loop
	do
	{
		// Skip ".", ".." and all directories
		if( ((FindFileData.dwFileAttributes & FILE_ATTRIBUTE_DIRECTORY) != 0) || strcmp(FindFileData.cFileName, ".") == 0 || strcmp(FindFileData.cFileName, "..") == 0)
		{
			continue;
		}

		if(endingString.size() > std::string(FindFileData.cFileName).size())
		{
			continue;
		}

		// Store filename into the vector if it starts with the given string
		if(endingString.size() > 0)
		{
			if(std::string(FindFileData.cFileName).rfind(endingString) == (std::string(FindFileData.cFileName).size() - endingString.size()) )
			{
				if(getOnlyFileName)
				{
					foundFiles.push_back(FindFileData.cFileName);
				}
				else
				{
					// File found: create a path to the file
					char filePath[2048] = {0};
					_snprintf(filePath, 2047, "%s%s", fullpath, FindFileData.cFileName);
					// Add it to vector of files found
					foundFiles.push_back(filePath);
				}
			}
		}
		else // Always store filename if a starting string has not been provided
		{
			if(getOnlyFileName)
			{
				foundFiles.push_back(FindFileData.cFileName);
			}
			else
			{
				// File found: create a path to the file
				char filePath[2048] = {0};
				_snprintf(filePath, 2047, "%s%s", fullpath, FindFileData.cFileName);
				// Add it to vector of files found
				foundFiles.push_back(filePath);
			}
		}
	}
	// Loop while we find more files
	while(FindNextFile(hFind, &FindFileData) != 0);

	// Release
	FindClose(hFind);

	sort(foundFiles.begin(), foundFiles.end(), StringCompare_Smart_Incr());

	foundFiles.resize( Min(nMaxItems, (int)foundFiles.size() ) );

	return true;
#else // not _MSC_VER
    DIR* directory = opendir(path.c_str());
    if(directory)
    {
        string parent(path);
        if(parent[parent.length()-1] != '/')
            parent.append("/");

        struct dirent dirEntry;
        struct dirent* res = &dirEntry;
        while((readdir_r(directory, &dirEntry, &res) == 0) && (res)) // thread-safe
            if((dirEntry.d_type == DT_REG) &&
                    (strncmp(dirEntry.d_name+(d_namlen-endingString.size()), endingString.c_str(), endingString.length()) == 0) &&
                    (strcmp(dirEntry.d_name, ".") != 0) &&
                    (strcmp(dirEntry.d_name, "..") != 0))
			if(getOnlyFileName)
			{
				foundFiles.push_back(dirEntry.d_name);
			}
			else
			{
                foundFiles.push_back(parent + dirEntry.d_name);
			}
        closedir(directory);

		sort(foundFiles.begin(), foundFiles.end(), StringCompare_Smart_Incr());

		foundFiles.resize( Min(nMaxItems, (int)foundFiles.size() ) );

        return true;
    }

    return false;
#endif // _MSC_VER
}



vtkPolyDataCollection* ReLOC::LoadPolyData(const std::vector<std::string> &filenames)
{
	vtkPolyDataCollection* polyDataCollection = vtkPolyDataCollection::New();
	vtkPolyData* poly;
	for(std::vector<std::string>::const_iterator iter = filenames.begin(); iter!= filenames.end(); ++iter)
	{
		poly = LoadPolyData(iter->data());
		if(poly == NULL)
		{
			polyDataCollection->Delete();
			return NULL;
		}
		polyDataCollection->AddItem(poly);
		poly->Delete();
	}
	return polyDataCollection;
}

//自行添加
vtkPolyDataCollection* ReLOC::LoadDataFromVector(const std::vector<vtkPolyData*>& polyDataList)
{
	vtkPolyDataCollection* polyDataCollection = vtkPolyDataCollection::New();

	for (const auto& polyData : polyDataList) {
		if (polyData == nullptr) {
			polyDataCollection->Delete();
			return nullptr;
		}

		polyDataCollection->AddItem(polyData);
	}

	return polyDataCollection;
}



vtkPolyData* ReLOC::LoadPolyData(const std::string &absFilename)
{
	std::string strFileName = absFilename;
	#ifndef BOOST_IS_NOT_INCLUDED
		boost::filesystem::path filepath(filename);
    #if defined (BOOST_FILESYSTEM_VERSION) && BOOST_FILESYSTEM_VERSION >= 3
      std::string ext = filepath.extension().string();
    #else
      std::string ext = filepath.extension();
    #endif
	#else
		std::string ext = strFileName.substr(strFileName.find_last_of("."));
	#endif
	std::transform(ext.begin(), ext.end(), ext.begin(), ::tolower);
	if (ext == ".ply")
		return LoadPly(strFileName.c_str());
	//else if (ext == ".off")
	//	return LoadOff(strFileName.c_str());
	//else if (ext == ".obj")
	//	return LoadOBJ(strFileName.c_str());
	//else if (ext == ".stl")
	//	return LoadSTL(strFileName.c_str());
	//else if (ext == ".vtk")
	//	return LoadVtk(strFileName.c_str());
	//else if (ext == ".vert")
	//	return LoadVertTri(strFileName.substr(0, strFileName.length() - ext.length()).c_str());
	//else if (ext == ".tri")
	//	return LoadVertTri(strFileName.substr(0, strFileName.length() - ext.length()).c_str());
	//else if (ext == ".pcd")
	//	return LoadPcd(strFileName.c_str());
	//else if (ext == ".txt")
	//	return LoadSimpleTxt(strFileName.c_str());
	//else if (ext == ".xyz")
	//	return LoadXYZ(strFileName.c_str());
	else
		throw runtime_error("ERROR Type not supported");

	return NULL;
}

//自行添加的从vector（PointImage）中读取点云函数
vtkPolyData* ReLOC::CreatePolyDataFromVector(const std::vector<Eigen::Vector3f>& points)
{
	// 创建VTK点集
	vtkSmartPointer<vtkPoints> vtkpoints = vtkSmartPointer<vtkPoints>::New();
	vtkpoints->SetDataTypeToFloat();

	// 将Eigen向量添加到VTK点集中
	for (const auto& point : points) {
		vtkpoints->InsertNextPoint(point.x(), point.y(), point.z());
	}

	// 创建顶点单元格
	vtkSmartPointer<vtkCellArray> vertices = vtkSmartPointer<vtkCellArray>::New();
	for (vtkIdType i = 0; i < static_cast<vtkIdType>(points.size()); ++i) {
		vertices->InsertNextCell(1);
		vertices->InsertCellPoint(i);
	}

	// 创建PolyData
	vtkPolyData* polyData = vtkPolyData::New();
	polyData->SetPoints(vtkpoints);
	polyData->SetVerts(vertices);

	return polyData;
}


vtkPolyData* ReLOC::LoadPly(const char* filename)
{
	vtkPLYReader  *plyReader = vtkPLYReader::New();
	plyReader->SetFileName(filename);
	plyReader->Update();
	int errCod = plyReader->GetErrorCode();
	if(errCod != vtkErrorCode::NoError)
	{
		const char* errString = vtkErrorCode::GetStringFromErrorCode(errCod);
		printf("\nERROR LoadPly: %s\n", errString);
		plyReader->Delete();
		return NULL;
	}

	vtkPolyData* polyData = vtkPolyData::New();
	polyData->ShallowCopy(plyReader->GetOutput());
	plyReader->Delete();
	return polyData;
}


void ReLOC::PreparePointCloudsForProcessing(vtkPolyDataCollection* polyDataCollection)
{
	if (polyDataCollection == nullptr) return;

	vtkPolyData* poly;
	polyDataCollection->InitTraversal();
	int processedCount = 0;
	int totalItems = polyDataCollection->GetNumberOfItems();

	for (int i = 0; i < totalItems; i++)
	{
		poly = polyDataCollection->GetNextItem();
		if (poly == nullptr || poly->GetNumberOfPoints() == 0) continue;

		int originalCells = poly->GetNumberOfCells();
		int originalPolys = poly->GetNumberOfPolys();
		//cout << "originalPolys:  " << originalPolys << endl;

		if (originalPolys == 0)
		{

			if (1)
			{
				CreateSurfaceFromPointCloud(poly);
				
				processedCount++;
			}
			else
			{
		
				CreateMeshWithDelaunay3D(poly);
			}
		}
	}

	polyDataCollection->InitTraversal();
}

bool ReLOC::CreateSurfaceFromPointCloud(vtkPolyData* pointCloud)
{
	if (pointCloud->GetNumberOfPoints() < 100) // 点数太少，表面重建效果不好
	{
		return false;
	}

	try
	{
		// 使用泊松重建
	/*		vtkNew<vtkPoissonReconstruction> poisson;
			poisson->SetInputData(pointCloud);
			poisson->SetDepth(8);
			poisson->Update();
			pointCloud->DeepCopy(poisson->GetOutput());
			return true;*/

		// 使用Delaunay 2D三角化
		vtkNew<vtkDelaunay2D> delaunay;
		delaunay->SetInputData(pointCloud);
		delaunay->SetTolerance(0.001);
		delaunay->SetAlpha(0.7);
		delaunay->Update();

		vtkPolyData* output = delaunay->GetOutput();
		if (output && output->GetNumberOfCells() > 0)
		{
			pointCloud->DeepCopy(output);
			return true;
		}
	}
	catch (...)
	{
		// 重建失败
	}

	return false;
}

bool ReLOC::CreateMeshWithDelaunay3D(vtkPolyData* pointCloud)
{
	try {

		vtkNew<vtkDelaunay3D> delaunay3D;
		delaunay3D->SetInputData(pointCloud);
		delaunay3D->SetTolerance(0.001);
		delaunay3D->SetAlpha(0.5);
		delaunay3D->Update();


		vtkNew<vtkDataSetSurfaceFilter> surfaceFilter;
		surfaceFilter->SetInputConnection(delaunay3D->GetOutputPort());
		surfaceFilter->Update();

		vtkPolyData* output = surfaceFilter->GetOutput();
		if (output && output->GetNumberOfCells() > 0) {
			pointCloud->DeepCopy(output);
			std::cout << "success " << std::endl;
			return true;
		}
	}
	catch (...) {
		cout << "fail" << endl;
	}
	return false;
}



//在里面增加点云poly cell的一步
void ReLOC::Preprocessing(vtkPolyDataCollection* &polyDataCollection)
{
	cout << "Computing normals...";
	PreparePointCloudsForProcessing(polyDataCollection);//新增
	CalcMeshNormals(polyDataCollection);
	CleanPolyData(polyDataCollection, true, 0.0);

	cout << "OK" << endl;
}


void ReLOC::CalcMeshNormals(vtkPolyDataCollection *polyDataCollection, const double dFeatureAngle)//默认dFeatureAngle=-1
{
	vtkPolyData* iter=NULL;
	polyDataCollection->InitTraversal();
	while((iter = polyDataCollection->GetNextItem()))
	{
		CalcMeshNormals(iter, dFeatureAngle);
	}
}


void ReLOC::CalcMeshNormals(vtkPolyData* polyData, const double dFeatureAngle)
{

	if (polyData == nullptr)
	{
		return;
	}

	vtkNew<vtkPolyDataNormals> polydataNormals;


	//if (polyData->GetPolys() == nullptr || polyData->GetPolys()->GetNumberOfCells() == 0)
	//{
	//	std::cout << "警告: 输入数据没有多边形单元，可能是纯点云" << std::endl;
	//	// 纯点云也可以算法线，继续执行
	//}

	if (dFeatureAngle < 0)
	{
		polydataNormals->SplittingOff();
	}
	else
	{
		polydataNormals->SplittingOn();
		polydataNormals->SetFeatureAngle(dFeatureAngle);
	}


	polydataNormals->SetInputData(polyData);
	polydataNormals->ComputePointNormalsOn();
	polydataNormals->AutoOrientNormalsOff();
	polydataNormals->ConsistencyOff();
	polydataNormals->ComputeCellNormalsOff();

	polydataNormals->Update();


	polyData->DeepCopy(polydataNormals->GetOutput());
	//cout<<"@@@@@@@@"<<polyData->GetPointData()->GetNormals()<<endl;
}

void ReLOC::CleanPolyData(vtkPolyDataCollection *polyDataCollection, const bool mergePoints, const double tolerance, bool removeNotPolysCells)
{
	vtkPolyData* iter=NULL;
	polyDataCollection->InitTraversal();
	while((iter = polyDataCollection->GetNextItem()))
	{
		
		CleanPolyData(iter, mergePoints, tolerance, removeNotPolysCells);

	}
}


void ReLOC::CleanPolyData(vtkPolyData* polyData, const bool mergePoints,const double tolerance, bool removeNotPolysCells)
{


	if (polyData == nullptr || polyData->GetNumberOfPoints() == 0)
	{
		return;
	}

	vtkSmartPointer<vtkPolyData> inputData = vtkSmartPointer<vtkPolyData>::New();
	inputData->ShallowCopy(polyData);
	vtkSmartPointer<vtkCleanPolyData> cleanPolyData = vtkSmartPointer<vtkCleanPolyData>::New();
	cleanPolyData->SetInputData(inputData);
	cleanPolyData->SetAbsoluteTolerance(tolerance);
	cleanPolyData->SetPointMerging(mergePoints);
	cleanPolyData->ToleranceIsAbsoluteOn();


	cleanPolyData->Update();

	vtkPolyData* output = cleanPolyData->GetOutput();
	if (output && output->GetNumberOfPoints() > 0)
	{
		polyData->DeepCopy(output);  
	}
	else
	{
		std::cerr << "Warning: CleanPolyData produced empty output" << std::endl;
	}
}


void ReLOC::RemoveNotPolysCells(vtkPolyData *polyData)
{
	polyData->GetLines()->Reset();
	polyData->GetStrips()->Reset();
	polyData->GetVerts()->Reset();
}

//mesh to VTK接口-并行
void ReLOC::ConvertOpenMeshToVTKPolyData_tbb(vtkPolyData* polyData, mastercontrol::AdtMesh& mesh)
{
	if (!polyData) {
		return;
	}

	std::vector<mastercontrol::AdtMesh::VertexHandle> validVertices;
	std::vector<mastercontrol::AdtMesh::FaceHandle> validFaces;

	for (mastercontrol::AdtMesh::VertexIter v_it = mesh.vertices_begin(); v_it != mesh.vertices_end(); ++v_it) {
		validVertices.push_back(*v_it);
	}
	for (mastercontrol::AdtMesh::FaceIter f_it = mesh.faces_begin(); f_it != mesh.faces_end(); ++f_it) {
		validFaces.push_back(*f_it);
	}

	vtkNew<vtkPoints> points;
	points->SetDataTypeToFloat();

	points->Allocate(static_cast<vtkIdType>(validVertices.size()));

	std::vector<vtkIdType> vertexIndexMap(mesh.n_vertices(), -1);

	tbb::spin_mutex pointsMutex;

	tbb::parallel_for(tbb::blocked_range<size_t>(0, validVertices.size()),
		[&](const tbb::blocked_range<size_t>& r) {
			for (size_t i = r.begin(); i < r.end(); ++i) {
				mastercontrol::AdtMesh::VertexHandle vh = validVertices[i];

				try {
					mastercontrol::AdtMesh::Point point = mesh.point(vh);

					if (std::isfinite(point[0]) && std::isfinite(point[1]) && std::isfinite(point[2]) &&
						!std::isnan(point[0]) && !std::isnan(point[1]) && !std::isnan(point[2])) {

						tbb::spin_mutex::scoped_lock lock(pointsMutex);
						vtkIdType vtkIndex = points->InsertNextPoint(
							static_cast<double>(point[0]),  
							static_cast<double>(point[1]),
							static_cast<double>(point[2])
						);

						vertexIndexMap[vh.idx()] = vtkIndex;
					}
				}
				catch (const std::exception& e) {
					// 输出错误信息用于调试
					std::cerr << "Error processing vertex " << vh.idx() << ": " << e.what() << std::endl;
					continue;
				}
				catch (...) {
					std::cerr << "Unknown error processing vertex " << vh.idx() << std::endl;
					continue;
				}
			}
		}
	);

	vtkIdType actualPoints = points->GetNumberOfPoints();

	if (actualPoints == 0) {
		std::cerr << "Warning: No points were inserted into VTK points!" << std::endl;
		return;
	}

	polyData->SetPoints(points);

	struct TriangleInfo {
		vtkIdType indices[3];
		bool valid;
	};
	tbb::concurrent_vector<TriangleInfo> triangleInfos;

	tbb::parallel_for(tbb::blocked_range<size_t>(0, validFaces.size()),
		[&](const tbb::blocked_range<size_t>& r) {
			for (size_t i = r.begin(); i < r.end(); ++i) {
				mastercontrol::AdtMesh::FaceHandle fh = validFaces[i];

				TriangleInfo triangle;
				triangle.valid = false;
				int vertexIndex = 0;
				bool validTriangle = true;

				try {
					for (mastercontrol::AdtMesh::FaceVertexIter fv_it = mesh.fv_begin(fh);
						fv_it != mesh.fv_end(fh) && vertexIndex < 3; ++fv_it) {

						int openMeshIndex = fv_it->idx();
						if (openMeshIndex >= 0 &&
							openMeshIndex < static_cast<int>(vertexIndexMap.size()) &&
							vertexIndexMap[openMeshIndex] != -1) {
							triangle.indices[vertexIndex++] = vertexIndexMap[openMeshIndex];
						}
						else {
							validTriangle = false;
							break;
						}
					}

					if (validTriangle && vertexIndex == 3) {
						triangle.valid = true;
						triangleInfos.push_back(triangle);
					}
				}
				catch (...) {
					continue;
				}
			}
		}
	);

	vtkNew<vtkCellArray> triangles;
	triangles->Allocate(static_cast<vtkIdType>(triangleInfos.size()));

	for (const auto& triangle : triangleInfos) {
		if (triangle.valid) {
			triangles->InsertNextCell(3, triangle.indices);
		}
	}

	polyData->SetPolys(triangles);
}

//mesh to VTK接口
void ReLOC::ConvertOpenMeshToVTKPolyData(vtkPolyData* polyData, mastercontrol::AdtMesh& mesh)
{
	// 创建顶点数组
	vtkPoints* points = vtkPoints::New();
	points->SetDataTypeToFloat();

	// 创建顶点索引映射表
	std::map<int, vtkIdType> vertexIndexMap;
	vtkIdType vtkVertexIndex = 0;

	// 首先收集所有顶点并建立映射关系
	for (mastercontrol::AdtMesh::VertexIter v_it = mesh.vertices_begin(); v_it != mesh.vertices_end(); ++v_it)
	{
		mastercontrol::AdtMesh::Point point = mesh.point(*v_it);
		points->InsertNextPoint(point[0], point[1], point[2]);
		vertexIndexMap[v_it->idx()] = vtkVertexIndex++;
	}

	polyData->SetPoints(points);
	points->Delete();

	// 创建三角形面片数组
	vtkCellArray* triangles = vtkCellArray::New();

	// 遍历所有面片
	for (mastercontrol::AdtMesh::FaceIter f_it = mesh.faces_begin(); f_it != mesh.faces_end(); ++f_it)
	{
		vtkIdType triangle[3];
		int vertexIndex = 0;

		// 遍历面的所有顶点
		for (mastercontrol::AdtMesh::FaceVertexIter fv_it = mesh.fv_begin(*f_it); fv_it != mesh.fv_end(*f_it); ++fv_it)
		{
			if (vertexIndex < 3) {
				// 使用映射表将OpenMesh顶点索引转换为VTK顶点索引
				int openMeshIndex = fv_it->idx();
				if (vertexIndexMap.find(openMeshIndex) != vertexIndexMap.end()) {
					triangle[vertexIndex++] = vertexIndexMap[openMeshIndex];
				}
				else {
					// 如果找不到映射关系，跳过这个面片
					vertexIndex = 0;
					break;
				}
			}
		}

		// 只有成功获取三个顶点时才添加三角形
		if (vertexIndex == 3) {
			triangles->InsertNextCell(3, triangle);
		}
	}

	polyData->SetPolys(triangles);
	triangles->Delete();

	// 可选：更新polyData
	polyData->Modified();
}
// VTK to Rigid 接口
void ReLOC::ConvertVTKTransformsToRigidMatrices(const std::vector<vtkTransform*>& vtkTransforms, std::vector<RigidMatrix>& rigidMatrices)
{
	//std::vector<Algorithm::RigidMatrix> rigidMatrices;
	rigidMatrices.reserve(vtkTransforms.size());

	for (vtkTransform* transform : vtkTransforms)
	{
		if (transform != nullptr)
		{
			// 获取 VTK 的 4x4 变换矩阵
			vtkMatrix4x4* vtkMat = transform->GetMatrix();

			// 提取旋转部分 (3x3)
			Eigen::Matrix3d rotation;
			for (int i = 0; i < 3; ++i) {
				for (int j = 0; j < 3; ++j) {
					rotation(i, j) = vtkMat->GetElement(i, j);
				}
			}

			// 提取平移部分 (3x1)
			Eigen::Vector3d translation;
			translation[0] = vtkMat->GetElement(0, 3);
			translation[1] = vtkMat->GetElement(1, 3);
			translation[2] = vtkMat->GetElement(2, 3);

			// 创建 RigidMatrix 对象
			rigidMatrices.emplace_back(rotation, translation);
		}
		else
		{
			// 如果遇到空指针，添加单位矩阵
			rigidMatrices.emplace_back();
		}
	}

}

//vector to VTK
vtkPolyData * ReLOC::ConvertToVtkPolyData(const std::tuple<std::vector<Eigen::Vector3f>, std::vector<Eigen::Vector3i>>&meshdata) {const std::vector<Eigen::Vector3f>&vertices = std::get<0>(meshdata);const std::vector<Eigen::Vector3i>&faces = std::get<1>(meshdata);
	
	vtkSmartPointer<vtkPoints> points = vtkSmartPointer<vtkPoints>::New();
	points->SetDataTypeToFloat();
	points->Allocate(vertices.size());
	
	for (const Eigen::Vector3f& vertex : vertices) {
		points->InsertNextPoint(vertex.data());
		
	}
	
	vtkSmartPointer<vtkCellArray> triangles = vtkSmartPointer<vtkCellArray>::New();
	vtkIdType cellArraySize = faces.size() * (3 + 1);
	triangles->Allocate(cellArraySize);
	
	for (const Eigen::Vector3i& face : faces) {
		triangles->InsertNextCell(3);
		triangles->InsertCellPoint(face.x());
		triangles->InsertCellPoint(face.y());
		triangles->InsertCellPoint(face.z());
		
	}
	
	vtkPolyData * polyData = vtkPolyData::New();
	polyData->SetPoints(points);
	polyData->SetPolys(triangles);
	
	return polyData;
	
}

//可视化mesh
VTK_MODULE_INIT(vtkRenderingOpenGL2);
VTK_MODULE_INIT(vtkInteractionStyle);
void ReLOC::VisualizeMesh(vtkPolyDataCollection* originalMeshes)
{
	// Create renderer
	vtkNew<vtkRenderer> renderer;
	renderer->SetBackground(0.1, 0.2, 0.4);

	// Create render window
	vtkNew<vtkRenderWindow> renderWindow;
	renderWindow->AddRenderer(renderer);
	renderWindow->SetSize(1200, 800);
	renderWindow->SetWindowName("ReLOC Registration Results");

	// Create interactor - 这是关键！
	vtkNew<vtkRenderWindowInteractor> interactor;
	interactor->SetRenderWindow(renderWindow);

	// 添加你的actors到这里...
	double colors[][3] = { {1,0,0}, {0,1,0}, {0,0,1} };

	originalMeshes->InitTraversal();
	for (int i = 0; i < originalMeshes->GetNumberOfItems(); i++)
	{
		vtkPolyData* mesh = originalMeshes->GetNextItem();

		vtkNew<vtkPolyDataMapper> mapper;
		mapper->SetInputData(mesh);

		vtkNew<vtkActor> actor;
		actor->SetMapper(mapper);
		actor->GetProperty()->SetColor(colors[i % 3]);
		actor->GetProperty()->SetPointSize(3);

		renderer->AddActor(actor);
	}

	// 重置相机并渲染
	renderer->ResetCamera();
	renderWindow->Render();

	// 打印调试信息
	std::cout << "Renderer has " << renderer->GetNumberOfPropsRendered() << " props" << std::endl;
	std::cout << "Window is " << (renderWindow->IsCurrent() ? "current" : "not current") << std::endl;

	// 启动交互器 - 这是显示窗口的关键！
	interactor->Start();
}

//可视化ReLOC
void ReLOC::VisualizeRegistrationResults(vtkPolyDataCollection* originalMeshes, const std::vector<vtkTransform*>& vPairwiseRigidMotions)
{
	// 创建渲染器、窗口和交互器
	vtkNew<vtkRenderer> renderer;
	renderer->SetBackground(0.1, 0.2, 0.4);

	vtkNew<vtkRenderWindow> renderWindow;
	renderWindow->AddRenderer(renderer);
	renderWindow->SetSize(1200, 800);
	renderWindow->SetWindowName("ReLOC Registration Results");

	vtkNew<vtkRenderWindowInteractor> interactor;
	interactor->SetRenderWindow(renderWindow);

	// 颜色数组
	double colors[][3] = { {1,0,0}, {0,1,0}, {0,0,1}, {1,1,0}, {1,0,1} };

	// 显示原始网格和变换后的网格
	originalMeshes->InitTraversal();
	for (int i = 0; i < originalMeshes->GetNumberOfItems(); i++)
	{
		vtkPolyData* mesh = originalMeshes->GetNextItem();

		//// 显示原始网格（半透明）
		//vtkNew<vtkPolyDataMapper> origMapper;
		//origMapper->SetInputData(mesh);
		//vtkNew<vtkActor> origActor;
		//origActor->SetMapper(origMapper);
		//origActor->GetProperty()->SetColor(colors[i % 5]);
		//origActor->GetProperty()->SetOpacity(0.3);
		//renderer->AddActor(origActor);


		vtkNew<vtkTransformFilter> transformFilter;
		transformFilter->SetInputData(mesh);
		// 显示变换后的网格（如果有变换矩阵）
		if (i < vPairwiseRigidMotions.size() && vPairwiseRigidMotions[i] != nullptr)
		{
			vtkSmartPointer<vtkTransform> inverseTransform = vPairwiseRigidMotions[i];
			inverseTransform->DeepCopy(vPairwiseRigidMotions[i]);  // 复制原变换
			inverseTransform->Inverse();  // 计算逆变换（核心步骤）


			transformFilter->SetTransform(inverseTransform);

			// 简洁版矩阵输出
			std::cout << "Mesh " << i << " Transform:" << std::endl;
			vtkMatrix4x4* matrix = inverseTransform->GetMatrix();

			// 只输出3x3旋转部分和平移部分
			std::cout << "Rotation & Scale:" << std::endl;
			for (int row = 0; row < 3; row++)
			{
				//std::cout << "  [ ";
				for (int col = 0; col < 3; col++)
				{
					std::cout << matrix->GetElement(row, col) << " ";
				}
				std::cout << matrix->GetElement(row, 3) << std::endl;
			}
		}
		else
		{
			//std::cout << "Mesh " << i << ": Identity transform" << std::endl;
			vtkNew<vtkTransform> identityTransform;
			transformFilter->SetTransform(identityTransform);
		}

		transformFilter->Update();
		vtkNew<vtkPolyDataMapper> transMapper;
		transMapper->SetInputConnection(transformFilter->GetOutputPort());
		vtkNew<vtkActor> transActor;
		transActor->SetMapper(transMapper);
		transActor->GetProperty()->SetColor(colors[i % 5]);
		transActor->GetProperty()->SetPointSize(2);
		renderer->AddActor(transActor);
	}

	// 渲染并启动交互
	renderer->ResetCamera();
	renderWindow->Render();
	interactor->Start();
}

void ReLOC::SavePolyDataToPLY(vtkPolyData* polyData, const std::string& outputPath, bool useBinary = true) {
	if (!polyData) {
		std::cerr << "Error: Input vtkPolyData is null!" << std::endl;
		return;
	}

	vtkSmartPointer<vtkPLYWriter> plyWriter = vtkSmartPointer<vtkPLYWriter>::New();
	plyWriter->SetInputData(polyData);
	plyWriter->SetFileName(outputPath.c_str());

	if (useBinary) {
		plyWriter->SetFileTypeToBinary();
	}
	else {
		plyWriter->SetFileTypeToASCII();
	}

	plyWriter->Write();

	std::cout << "Saved to: " << outputPath << std::endl;
}

