#include "ReLOC.h"

#include "ReLOC_utils.h"


#include <stdexcept>

#include <vtkSmartPointer.h>
#include <vtkPoints.h>
#include <vtkPolyData.h>
#include <vtkArrowSource.h>
#include <vtkTransform.h>
#include <vtkTransformPolyDataFilter.h>
#include <vtkPolyDataMapper.h>
#include <vtkActor.h>
#include <vtkRenderer.h>
#include <vtkRenderWindow.h>
#include <vtkRenderWindowInteractor.h>
#include <vtkProperty.h>
#include <vtkAxesActor.h>
#include <vtkSphereSource.h> 

using namespace::std;


ReLOC::ReLOC::ReLOC():
	m_cMeshes(NULL),
	m_idx_trg_prev(-1),
	m_meanMeshRes(-1),
	m_verbose(false),
	m_useRandomDetector(false),
	m_ptrDetector(NULL),
	m_ptrDescriptor(NULL),
	m_ptrMatcher(NULL),
	m_houghSpace(NULL),
	m_houghSigmaFactor(2.0f),
	m_houghBinSizeInMeshRes(3.0f),//S_bin=2
	//m_houghBBoxSizeFactor(2.8f) //1.4 in the paper，f_hough
	m_houghBBoxSizeFactor(1.4f) //1.4 in the paper，f_hough
{
}


ReLOC::ReLOC::~ReLOC()
{
	deallocate();
}

void ReLOC::ReLOC::deallocate()
{
	DeleteTransforms(m_vPairwiseTransforms);	

	if(m_ptrDetector)
	{
		delete m_ptrDetector;
		m_ptrDetector = NULL;
	}

	if(m_ptrDescriptor)
	{
		delete m_ptrDescriptor;
		m_ptrDescriptor = NULL;
	}

	if(m_ptrMatcher)
	{
		delete m_ptrMatcher;
		m_ptrMatcher = NULL;
	}

	DestroyHoughSpace(m_houghSpace);

	m_vViewPairs.clear();

	m_meanMeshRes = -1.0;
}



bool ReLOC::ReLOC::PrepareRegistration(vtkPolyDataCollection* cMeshes, const double meanMeshRes, const std::vector< std::pair<int,int> > &vViewPairs)
{
	deallocate();

	m_cMeshes = cMeshes;		
	int nMeshes = m_cMeshes->GetNumberOfItems();

	//Compute mesh resolution
	m_meanMeshRes = meanMeshRes;
	if(m_meanMeshRes == -1)
	{
		//m_meanMeshRes = ComputeMeshResolution(m_cMeshes);
		m_meanMeshRes =0.1915;//输入点云的点距相对固定，直接设置减少计算时间

	}

	//Detection
	if(m_useRandomDetector)
	{	
		m_randomDetectorParams.radius = m_randomDetectorParams.radius * m_meanMeshRes;
		m_ptrDetector = new Random3DDetector(m_randomDetectorParams);
	}
	else
	{

		m_flatPoints3DDetectorParams.radius = m_flatPoints3DDetectorParams.radius * m_meanMeshRes;
		m_flatPoints3DDetectorParams.partitionRadius = m_flatPoints3DDetectorParams.partitionRadius * m_meanMeshRes;
		m_flatPoints3DDetectorParams.excludedPointsRadius = m_flatPoints3DDetectorParams.excludedPointsRadius * m_meanMeshRes;
		m_flatPoints3DDetectorParams.partitionRadius_Hierarchical = m_flatPoints3DDetectorParams.partitionRadius_Hierarchical * m_meanMeshRes;
		m_ptrDetector = new FlatPoints3DDetector(m_flatPoints3DDetectorParams);

	}
	cout << "m_meanMeshRes:    " << m_meanMeshRes << endl;


	//extract features
	for(int fi=0; fi<nMeshes; fi++)
	{
		if(m_verbose)
		{
			cout << "Detection - Mesh: " << fi << "/" << nMeshes-1 << endl;
		}
		vtkPolyData* mesh = (vtkPolyData*)(cMeshes->GetItemAsObject(fi));



		Feature3D* feat;

		int numFeats = m_ptrDetector->extract(mesh, feat);




		//push features of current mesh in FeaturesVect
		m_ptrDetector->getNumFeaturesVect().push_back(numFeats);//getNumFeaturesVect()存每个视图下提取到的feature的数量


		if(numFeats>0)
		{		
			Feature3D* feat3D = new Feature3D[numFeats];



			memcpy(feat3D, m_ptrDetector->getFeatures(), sizeof(Feature3D)*numFeats);
			m_ptrDetector->getFeaturesVect().push_back(feat3D);



		}
		else
		{
			m_ptrDetector->getFeaturesVect().push_back(NULL);
		}
		if(m_verbose)
		{
			cout << "N feats: " << numFeats << endl;
		}
		if (numFeats == 0)
		{
			cout << "ReLOC fail because N feats = 0 " << endl;
			return false;
		}
	}




	//Description
	m_LRFDescriptor_1_Params.meshRes = m_meanMeshRes;
	m_ptrDescriptor = new LRFDescriptor_1(m_LRFDescriptor_1_Params);

	//perform description
	m_vDescs.clear();
	for(int fi=0; fi<nMeshes; fi++)
	{
		if(m_verbose)
		{
			cout << "Description - Mesh: " << fi << "/" << nMeshes-1 << endl;
		}
		vtkPolyData* mesh = (vtkPolyData*)(cMeshes->GetItemAsObject(fi));

		Desc desc;

		Feature3D* feat = m_ptrDetector->getFeaturesVect()[fi];
		int numFeats = m_ptrDetector->getNumFeaturesVect()[fi];
		m_ptrDescriptor->describe(mesh, feat, desc, numFeats );

		m_vDescs.push_back(desc);
	}

		//int idx_trg = 0;
		//Feature3D* feat3D_trg = m_ptrDetector->getFeaturesVect()[idx_trg];
		////Feature3D* feat3D_trg = feat;
		//cout << feat3D_trg[idx_trg].rf[0] << " " << feat3D_trg[idx_trg].rf[1] << " " << feat3D_trg[idx_trg].rf[2] << " " << feat3D_trg[idx_trg].x << endl;
		//cout << feat3D_trg[idx_trg].rf[3] << " " << feat3D_trg[idx_trg].rf[4] << " " << feat3D_trg[idx_trg].rf[5] << " " << feat3D_trg[idx_trg].y << endl;
		//cout << feat3D_trg[idx_trg].rf[6] << " " << feat3D_trg[idx_trg].rf[7] << " " << feat3D_trg[idx_trg].rf[8] << " " << feat3D_trg[idx_trg].z << endl;
		//cout <<"@@@@"<< m_ptrDetector->getFeaturesVect()[0].;

	//Matching
	m_ptrMatcher = new LRFMatcher_1(m_LRFMatcher_1_Params);

	m_vViewPairs = vViewPairs;
	if(m_vViewPairs.size() == 0)
	{
		CalcAllViewPairs(m_vViewPairs, m_cMeshes->GetNumberOfItems());
	}
	m_idx_trg_prev = -1;

	m_vPairwiseTransforms.resize(m_vViewPairs.size(), NULL);


	//Hough voting
	GetCentroids_cMeshes(m_cMeshes, m_vMeshCentroids);				//compute centroids of each partial view
	GetBBox_StdDev_Clouds(m_cMeshes, m_vMeshBBoxes, m_vMeshCentroids, m_houghSigmaFactor); //estimate hough space extension for each partial view
	GetCentroidsWrtLRFs(m_vMeshCentroids, m_ptrDetector->getFeaturesVect(), m_ptrDetector->getNumFeaturesVect(), m_vvCentroidsWrtLRF);	//express each centroid w.r.t. each LRF for each partial view ,质心转换到LRF坐标

	//ransac
	m_RANSAC.Allocate(m_meanMeshRes);

    return true;
}

std::vector<vtkTransform*> &ReLOC::ReLOC::Align(vtkPolyDataCollection* cMeshes, const double meanMeshRes, const std::vector< std::pair<int,int> > &vViewPairs)
{

	bool isPrepareSuccess = PrepareRegistration(cMeshes, meanMeshRes, vViewPairs);

	if (isPrepareSuccess)
	{
		for (size_t pa = 0; pa < m_vViewPairs.size(); pa++)
		{
			int idx_trg = m_vViewPairs[pa].first;
			int idx_ref = m_vViewPairs[pa].second;

			if (m_verbose)
				cout << "Align pair: " << pa << " / " << m_vViewPairs.size() << "\ttrg: " << idx_trg << "\tref: " << idx_ref << " ... ";

			m_vPairwiseTransforms[pa] = Align(idx_trg, idx_ref, cMeshes);
		}
		DestroyHoughSpace(m_houghSpace);
		return m_vPairwiseTransforms;
	}
	else
	{
		DestroyHoughSpace(m_houghSpace);
		return m_vPairwiseTransforms;
	}
}


vtkTransform* ReLOC::ReLOC::Align(const int idx_trg, const int idx_ref, vtkPolyDataCollection* cMeshes)
{


	if(m_vDescs[idx_ref].getNumDesc() == 0)
	{
		if(m_verbose)
			cout << "No ref Desc" << endl;
		return NULL;
	}

	if(m_vDescs[idx_trg].getNumDesc() == 0)
	{
		if(m_verbose)
			cout << "No trg Desc" << endl;
		return NULL;
	}

	FeatureMatch* matches = NULL;
	int nMatches = 0;
	m_ptrMatcher->setReference(m_vDescs[idx_ref]);
	nMatches = m_ptrMatcher->match(m_vDescs[idx_trg], matches);			
	if(m_verbose)
		cout << "Matches: " << nMatches << endl;
	if(nMatches == 0)
	{
		if(m_verbose)
			cout << "No matches" << endl;
		return NULL;
	}

	const Feature3D* feat3D_trg = m_ptrDetector->getFeaturesVect()[idx_trg];
	const int nFeat3D_trg = m_ptrDetector->getNumFeaturesVect()[idx_trg];
	const Feature3D* feat3D_ref = m_ptrDetector->getFeaturesVect()[idx_ref];
	const int nFeat3D_ref = m_ptrDetector->getNumFeaturesVect()[idx_ref];

	////用于显示特征的坐标可视化
	//const Feature3D* features = m_ptrDetector->getFeaturesVect()[idx_trg];
	//int numFeatures = m_ptrDetector->getNumFeaturesVect()[idx_trg];
	//// 转换为vector便于处理
	//std::vector<Feature3D> featureVec(features, features + numFeatures);
	//// 可视化（同时显示原始网格）
	//vtkPolyData* originalMesh = (vtkPolyData*)(cMeshes->GetItemAsObject(0));
	//VisualizeFeatureFrames(featureVec, originalMesh);




	//if (idx_trg == 0)
	//{
	//	Feature3D* feat3D_trg = m_ptrDetector->getFeaturesVect()[idx_trg];
	//	//Feature3D* feat3D_trg = feat;
	//	cout << feat3D_trg[idx_trg].rf[0] << " " << feat3D_trg[idx_trg].rf[1] << " " << feat3D_trg[idx_trg].rf[2] << " " << feat3D_trg[idx_trg].x << endl;
	//	cout << feat3D_trg[idx_trg].rf[3] << " " << feat3D_trg[idx_trg].rf[4] << " " << feat3D_trg[idx_trg].rf[5] << " " << feat3D_trg[idx_trg].y << endl;
	//	cout << feat3D_trg[idx_trg].rf[6] << " " << feat3D_trg[idx_trg].rf[7] << " " << feat3D_trg[idx_trg].rf[8] << " " << feat3D_trg[idx_trg].z << endl;
	//	////cout <<"@@@@"<< m_ptrDetector->getFeaturesVect()[0].;
	//}

	vector< MaximumContainer<unsigned short int> > vMaxima_afterRansac;

	//hough voting
	//only if mesh_trg has changed allocate a new hough space
	if(m_idx_trg_prev != idx_trg)
	{
		DestroyHoughSpace(m_houghSpace);
		CreateHoughSpace(m_houghSpace, &m_vMeshBBoxes[idx_trg*6], m_houghBinSizeInMeshRes * m_meanMeshRes, m_houghBBoxSizeFactor);
	}
	m_idx_trg_prev = idx_trg;

	//given the coordinates of the centroid of mesh_ref represented w.r.t. LRFs of mesh_ref, represents the coordinates w.r.t the LRFs of mesh_trg
	vector<float> transformedCentroidSpace;
	vector<unsigned short int> vWeights;
	CreateTransformedCentroidSpace(matches, nMatches, feat3D_trg, m_vvCentroidsWrtLRF[idx_ref], transformedCentroidSpace, vWeights, false );
	//CreateTransformedCentroidSpace_new(matches, nMatches, feat3D_trg, feat3D_ref, m_vvCentroidsWrtLRF[idx_ref], transformedCentroidSpace, vWeights, false);

	vector< MaximumContainer<unsigned short int> > vMaxima;
	PopulateHoughSpaceAndFindMaxima(m_houghSpace, transformedCentroidSpace, vWeights, vMaxima);

	vector<FeatureMatch> houghMatches;
	ObtainHoughMatches(vMaxima, matches, houghMatches);

	if(m_verbose)
		cout << "Hough set size: " << houghMatches.size() << endl;

	if(!houghMatches.size())
	{
		if(m_verbose)
			cout << "No matches after Hough voting" << endl;
		return NULL;
	}

	
	//RANSAC
	vtkTransform* ransacTransform = m_RANSAC.Apply(houghMatches, feat3D_trg, nFeat3D_trg, feat3D_ref, nFeat3D_ref);

	if( (!m_RANSAC.outTransform) || (m_RANSAC.consensusSetSize<3) )
	{
		if(m_verbose)
			cout << "RANSAC failed: No consensus set" << endl;
		return NULL;
	}

	if(m_verbose)
		cout << "Consensus set size: " << m_RANSAC.consensusSetSize << endl;

	return Duplicate(m_RANSAC.outTransform);

}

#ifdef SLAM_RELOC_MULTI_CANDIDATE
std::vector<vtkTransform*> ReLOC::ReLOC::AlignCandidates(vtkPolyDataCollection* cMeshes, const double meanMeshRes, const std::vector< std::pair<int,int> > &vViewPairs, int maxCandidates)
{
	std::vector<vtkTransform*> candidates;
	if (maxCandidates <= 0)
	{
		return candidates;
	}

	bool isPrepareSuccess = PrepareRegistration(cMeshes, meanMeshRes, vViewPairs);
	if (!isPrepareSuccess)
	{
		DestroyHoughSpace(m_houghSpace);
		return candidates;
	}

	for (size_t pa = 0; pa < m_vViewPairs.size() && static_cast<int>(candidates.size()) < maxCandidates; pa++)
	{
		int idx_trg = m_vViewPairs[pa].first;
		int idx_ref = m_vViewPairs[pa].second;

		if (m_verbose)
			cout << "AlignCandidates pair: " << pa << " / " << m_vViewPairs.size() << "\ttrg: " << idx_trg << "\tref: " << idx_ref << " ... ";

		std::vector<vtkTransform*> pairCandidates = AlignCandidates(idx_trg, idx_ref, cMeshes, maxCandidates - static_cast<int>(candidates.size()));
		candidates.insert(candidates.end(), pairCandidates.begin(), pairCandidates.end());
	}

	DestroyHoughSpace(m_houghSpace);
	return candidates;
}

std::vector<vtkTransform*> ReLOC::ReLOC::AlignCandidates(const int idx_trg, const int idx_ref, vtkPolyDataCollection* cMeshes, int maxCandidates)
{
	std::vector<vtkTransform*> candidates;
	if (maxCandidates <= 0)
	{
		return candidates;
	}

	if(m_vDescs[idx_ref].getNumDesc() == 0)
	{
		if(m_verbose)
			cout << "No ref Desc" << endl;
		return candidates;
	}

	if(m_vDescs[idx_trg].getNumDesc() == 0)
	{
		if(m_verbose)
			cout << "No trg Desc" << endl;
		return candidates;
	}

	FeatureMatch* matches = NULL;
	int nMatches = 0;
	m_ptrMatcher->setReference(m_vDescs[idx_ref]);
	nMatches = m_ptrMatcher->match(m_vDescs[idx_trg], matches);
	if(m_verbose)
		cout << "Matches: " << nMatches << endl;
	if(nMatches == 0)
	{
		if(m_verbose)
			cout << "No matches" << endl;
		return candidates;
	}

	const Feature3D* feat3D_trg = m_ptrDetector->getFeaturesVect()[idx_trg];
	const int nFeat3D_trg = m_ptrDetector->getNumFeaturesVect()[idx_trg];
	const Feature3D* feat3D_ref = m_ptrDetector->getFeaturesVect()[idx_ref];
	const int nFeat3D_ref = m_ptrDetector->getNumFeaturesVect()[idx_ref];

	if(m_idx_trg_prev != idx_trg)
	{
		DestroyHoughSpace(m_houghSpace);
		CreateHoughSpace(m_houghSpace, &m_vMeshBBoxes[idx_trg*6], m_houghBinSizeInMeshRes * m_meanMeshRes, m_houghBBoxSizeFactor);
	}
	m_idx_trg_prev = idx_trg;

	vector<float> transformedCentroidSpace;
	vector<unsigned short int> vWeights;
	CreateTransformedCentroidSpace(matches, nMatches, feat3D_trg, m_vvCentroidsWrtLRF[idx_ref], transformedCentroidSpace, vWeights, false);

	vector< MaximumContainer<unsigned short int> > vMaxima;
	PopulateHoughSpaceAndFindMaximaTopK(m_houghSpace, transformedCentroidSpace, vWeights, vMaxima, maxCandidates);

	if(m_verbose)
		cout << "Hough maxima count: " << vMaxima.size() << endl;

	for (size_t maximaIndex = 0; maximaIndex < vMaxima.size() && static_cast<int>(candidates.size()) < maxCandidates; ++maximaIndex)
	{
		vector<FeatureMatch> houghMatches;
		ObtainHoughMatches(vMaxima, matches, houghMatches, static_cast<int>(maximaIndex));
		if(m_verbose)
			cout << "Hough set size[" << maximaIndex << "]: " << houghMatches.size() << endl;
		if(!houghMatches.size())
		{
			continue;
		}

		vtkTransform* ransacTransform = m_RANSAC.Apply(houghMatches, feat3D_trg, nFeat3D_trg, feat3D_ref, nFeat3D_ref);
		if((!m_RANSAC.outTransform) || (m_RANSAC.consensusSetSize < 3))
		{
			if(m_verbose)
				cout << "RANSAC failed for maxima " << maximaIndex << ": No consensus set" << endl;
			continue;
		}

		if(m_verbose)
			cout << "Consensus set size[" << maximaIndex << "]: " << m_RANSAC.consensusSetSize << endl;
		candidates.push_back(Duplicate(m_RANSAC.outTransform));
	}
	return candidates;
}
#endif

vtkTransform* ReLOC::ReLOC::Align(vtkPolyData* mesh_trg, vtkPolyData* mesh_ref)
{
	vtkPolyDataCollection* cMeshes = vtkPolyDataCollection::New();
	cMeshes->AddItem(mesh_trg);
	cMeshes->AddItem(mesh_ref);

	vector<vtkTransform*> vTransforms = Align(cMeshes);

	return vTransforms[0];
}

//// 创建可视化局部坐标系的函数
//void ReLOC::ReLOC::VisualizeFeatureFrames(const std::vector<Feature3D>& features, vtkPolyData* originalMesh)
//{
//	//// 创建渲染器和窗口
//	//vtkSmartPointer<vtkRenderer> renderer = vtkSmartPointer<vtkRenderer>::New();
//	//vtkSmartPointer<vtkRenderWindow> renderWindow = vtkSmartPointer<vtkRenderWindow>::New();
//	//vtkSmartPointer<vtkRenderWindowInteractor> interactor = vtkSmartPointer<vtkRenderWindowInteractor>::New();
//
//	//renderWindow->AddRenderer(renderer);
//	//interactor->SetRenderWindow(renderWindow);
//
//	//// 如果有原始网格，先添加到渲染器
//	//if (originalMesh) {
//	//	vtkSmartPointer<vtkPolyDataMapper> meshMapper = vtkSmartPointer<vtkPolyDataMapper>::New();
//	//	meshMapper->SetInputData(originalMesh);
//
//	//	vtkSmartPointer<vtkActor> meshActor = vtkSmartPointer<vtkActor>::New();
//	//	meshActor->SetMapper(meshMapper);
//	//	meshActor->GetProperty()->SetOpacity(0.3); // 半透明显示
//	//	meshActor->GetProperty()->SetColor(0.8, 0.8, 0.8); // 灰色
//
//	//	renderer->AddActor(meshActor);
//	//}
//
//	//// 为每个特征点创建坐标系
//	//for (const auto& feat : features) {
//	//	// 特征点位置（坐标系原点）
//	//	double origin[3] = { feat.x, feat.y, feat.z };
//
//	//	// 提取三个坐标轴方向（rf矩阵的列向量）
//	//	double xAxis[3] = { feat.rf[0], feat.rf[1], feat.rf[2] };  // 第一列：X轴
//	//	double yAxis[3] = { feat.rf[3], feat.rf[4], feat.rf[5] };  // 第二列：Y轴  
//	//	double zAxis[3] = { feat.rf[6], feat.rf[7], feat.rf[8] };  // 第三列：Z轴
//
//	//	// 可视化三个坐标轴
//	//	VisualizeAxis(renderer, origin, xAxis, 1.0, 0.0, 0.0, feat.scale); // 红色-X轴
//	//	VisualizeAxis(renderer, origin, yAxis, 0.0, 1.0, 0.0, feat.scale); // 绿色-Y轴
//	//	VisualizeAxis(renderer, origin, zAxis, 0.0, 0.0, 1.0, feat.scale); // 蓝色-Z轴
//
//	//	// 可选：在原点添加一个小球标记
//	//	vtkSmartPointer<vtkSphereSource> sphere = vtkSmartPointer<vtkSphereSource>::New();
//	//	sphere->SetCenter(origin);
//	//	sphere->SetRadius(feat.scale * 0.1);
//	//	sphere->SetPhiResolution(8);
//	//	sphere->SetThetaResolution(8);
//
//	//	vtkSmartPointer<vtkPolyDataMapper> sphereMapper = vtkSmartPointer<vtkPolyDataMapper>::New();
//	//	sphereMapper->SetInputConnection(sphere->GetOutputPort());
//
//	//	vtkSmartPointer<vtkActor> sphereActor = vtkSmartPointer<vtkActor>::New();
//	//	sphereActor->SetMapper(sphereMapper);
//	//	sphereActor->GetProperty()->SetColor(1.0, 1.0, 0.0); // 黄色
//
//	//	renderer->AddActor(sphereActor);
//	//}
//
//	//// 设置背景色并启动交互
//	//renderer->SetBackground(0.1, 0.1, 0.1); // 深灰色背景
//	//renderWindow->SetSize(800, 600);
//	//renderWindow->Render();
//	//interactor->Start();
//}

// 辅助函数：可视化单个坐标轴
//void ReLOC::ReLOC::VisualizeAxis(vtkRenderer* renderer, const double origin[3], const double direction[3],double red, double green, double blue, double scale)
//{
//	// 创建箭头源
//	vtkSmartPointer<vtkArrowSource> arrow = vtkSmartPointer<vtkArrowSource>::New();
//	arrow->SetTipResolution(12);
//	arrow->SetShaftResolution(8);
//
//	// 创建变换：将箭头从默认方向旋转到目标方向
//	vtkSmartPointer<vtkTransform> transform = vtkSmartPointer<vtkTransform>::New();
//
//	// 计算旋转：从默认的X轴方向旋转到目标方向
//	double defaultAxis[3] = { 1, 0, 0 }; // 箭头默认沿X轴方向
//	double targetAxis[3];
//	// 复制原始方向向量（避免修改输入参数）
//	for (int i = 0; i < 3; ++i) {
//		targetAxis[i] = direction[i];
//	}
//
//	// 归一化向量（修正错误的关键：使用单参数版本）
//	vtkMath::Normalize(defaultAxis);  // 原地归一化defaultAxis
//	vtkMath::Normalize(targetAxis);   // 原地归一化targetAxis
//
//	// 计算旋转角度（弧度转角度）
//	double angle = vtkMath::AngleBetweenVectors(defaultAxis, targetAxis);
//	angle = vtkMath::DegreesFromRadians(angle);
//
//	// 计算旋转轴（叉积）
//	double axis[3];
//	vtkMath::Cross(defaultAxis, targetAxis, axis);
//	double axisNorm = vtkMath::Norm(axis);
//
//	// 应用旋转（处理特殊情况）
//	if (axisNorm > 1e-6) {
//		vtkMath::Normalize(axis);
//		transform->RotateWXYZ(angle, axis);
//	}
//	else if (angle > 90.0) {
//		transform->RotateWXYZ(180, 0, 1, 0);
//	}
//
//	// 平移和缩放
//	transform->Translate(origin);
//	transform->Scale(scale, scale, scale);
//
//	// 应用变换并创建可视化组件
//	vtkSmartPointer<vtkTransformPolyDataFilter> transformFilter = vtkSmartPointer<vtkTransformPolyDataFilter>::New();
//	transformFilter->SetInputConnection(arrow->GetOutputPort());
//	transformFilter->SetTransform(transform);
//	transformFilter->Update();
//
//	vtkSmartPointer<vtkPolyDataMapper> mapper = vtkSmartPointer<vtkPolyDataMapper>::New();
//	mapper->SetInputConnection(transformFilter->GetOutputPort());
//
//	vtkSmartPointer<vtkActor> actor = vtkSmartPointer<vtkActor>::New();
//	actor->SetMapper(mapper);
//	actor->GetProperty()->SetColor(red, green, blue);
//
//	renderer->AddActor(actor);
//}
