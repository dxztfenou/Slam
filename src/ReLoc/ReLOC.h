#ifndef RELOC
#define RELOC

#include "ReLOC_RANSAC.h"
#include "ReLOC_Hough.h"

#include <array>
#include <cstdint>
#include <vector>

#include "vtkTransform.h"
#include "vtkPolyDataCollection.h"



namespace ReLOC
{
	enum class RawAlignmentStage : std::uint8_t
	{
		NotRun,
		Preparation,
		Descriptor,
		Matching,
		Hough,
		Ransac,
		Transform
	};

	struct RawViewDiagnostics
	{
		int featureCount = 0;
		int descriptorCount = 0;
		int descriptorLength = 0;
		std::uint64_t featureOrderHash = 0;
		std::uint64_t featureSetHash = 0;
		std::uint64_t featurePositionOrderHash = 0;
		std::uint64_t featureReferenceFrameOrderHash = 0;
		std::uint64_t featureScalarOrderHash = 0;
		std::uint64_t descriptorValueOrderHash = 0;
	};

	struct RawPairDiagnostics
	{
		int targetViewIndex = -1;
		int referenceViewIndex = -1;
		RawAlignmentStage stage = RawAlignmentStage::NotRun;
		int rawMatchCount = 0;
		int houghMaximaCount = 0;
		int houghSupportCount = 0;
		int ransacConsensusCount = 0;
		double ransacConsensusRatio = 0.0;
		std::uint64_t ransacConsensusIndexOrderHash = 0;
		std::uint64_t ransacConsensusIndexSetHash = 0;
		std::uint64_t ransacConsensusMatchOrderHash = 0;
		std::uint64_t ransacConsensusMatchSetHash = 0;
		std::uint64_t ransacConsensusMatchIdentityOrderHash = 0;
		std::uint64_t ransacConsensusMatchIdentitySetHash = 0;
		std::uint64_t ransacConsensusMatchScoreOrderHash = 0;
		std::uint64_t ransacConsensusTargetPointOrderHash = 0;
		std::uint64_t ransacConsensusReferencePointOrderHash = 0;
		bool transformValid = false;
		std::array<double, 16> transform{};
	};

	struct RawRunDiagnostics
	{
		bool preparationSucceeded = false;
		int transformSlotCount = 0;
		int validTransformCount = 0;
		std::vector<RawViewDiagnostics> views;
		std::vector<RawPairDiagnostics> pairs;
	};

	/** \brief Pairwise 3D registration algorithm "Registration by Local Orientation Cues" (ReLOC) proposed in:
	*  Petrelli A., Di Stefano L., "Pairwise registration by local orientation cues", Computer Graphics Forum, 2015
	*
	* \author Alioscia Petrelli
	*/
	class ReLOC
	{
	public:
		ReLOC();
		virtual ~ReLOC();

		/** \brief Return the rigid motion that moves mesh_ref against mesh_trg.
		*
		*/
		vtkTransform* Align(vtkPolyData* mesh_trg, vtkPolyData* mesh_ref);


		/** \brief perform the registration of each pair of views listed in vViewPairs.
		* \param cMeshes partial views to align.
		* \param meanMeshRes The mean mesh resolution of cMeshes. If not provided, the method computes the mean mesh resolution of cMeshes.
		* \param vViewPairs Pairs of views the algorithm attempts to align. If not provided the algorithm attempts to align each pair af views.
		* \return List of pairwise rigid motions that align the pair of views lited in vViewPairs. Each rigid motion represents the rigid motion that moves the second view against the first.
		*/
		std::vector<vtkTransform*> &Align(vtkPolyDataCollection* cMeshes, const double meanMeshRes = -1.0, const std::vector< std::pair<int,int> > &vViewPairs = std::vector< std::pair<int,int> >());

		/** \brief Initialize the algorithm, extract feature points and computes local reference frames by applying FLARE algorithm.
		* \param cMeshes partial views to align.
		* \param meanMeshRes The mean mesh resolution of cMeshes. If not provided, the method computes the mean mesh resolution of cMeshes.
		* \param vViewPairs indices of the pairs of views the algorithm attempts to align. If not provided the algorithm attempts to align each pair af views.
		*/
		bool PrepareRegistration(vtkPolyDataCollection* cMeshes, const double meanMeshRes = -1.0, const std::vector< std::pair<int,int> > &vViewPairs = std::vector< std::pair<int,int> >());

		/** \brief Return the rigid motion that moves views idx_ref against idx_trg.
		*
		* PrepareRegistration() method has to be previously called.
		*/
		vtkTransform* Align(const int idx_trg, const int idx_ref, vtkPolyDataCollection* cMeshes);

#ifdef SLAM_RELOC_MULTI_CANDIDATE
		/** \brief Experimental multi-candidate registration entry point that prepares descriptors before collecting candidates. */
		std::vector<vtkTransform*> AlignCandidates(vtkPolyDataCollection* cMeshes, const double meanMeshRes, const std::vector< std::pair<int,int> > &vViewPairs, int maxCandidates);

		/** \brief Experimental multi-candidate alignment path. Macro-gated so the original API remains the default build path. */
		std::vector<vtkTransform*> AlignCandidates(const int idx_trg, const int idx_ref, vtkPolyDataCollection* cMeshes, int maxCandidates);
#endif


		void Verbose(const bool verbose){m_verbose = verbose;}

		/** \brief Use random detector instead of the detector that extracts flat points. */
		void UseRandomDetector(const bool useRandomDetector){m_useRandomDetector = useRandomDetector;}

		RandomDetectorParams &GetRandomDetectorParams(){return m_randomDetectorParams;}

		/** \brief Get the flat points detector. Useful to set R_f, R_discard, R1_search, R2_search, T1_search, T2_search parameters. */
		FlatPoints3DDetectorParams &GetFlatPoints3DDetectorParams(){return m_flatPoints3DDetectorParams;}
		
		/** \brief Get the FLARE object. Useful to set R_z and R_x parameters. */
		FLAREparams &GetFLAREParams(){return m_LRFDescriptor_1_Params.flareParams;}

		/** \brief Get the RANSAC object. Useful to set T_ransac, N_ransac and P_ransac parameters. */
		Ransac &GetRansac(){return m_RANSAC;}

		const RawRunDiagnostics &GetLastRawRunDiagnostics() const { return m_lastRawRunDiagnostics; }

		/** \brief Get the matcher of LRF computed with FLARE algorithm. Useful to set T_D parameter. */
		LRFMatcher_1_Params &GetFLAREMatcherParams(){return m_LRFMatcher_1_Params;}

		/** \brief Set the extent of the Hough space in unit of the standard deviation of points coordinates.*/
		void SetHoughSigmaFactor(const float houghSigmaFactor){m_houghSigmaFactor = houghSigmaFactor;}

		/** \brief Set  the bin size of the Hough space in unit of mesh resolution (Sbin).*/
		void SetHoughBinSizeInMeshRes(const float houghBinSizeInMeshRes){m_houghBinSizeInMeshRes = houghBinSizeInMeshRes;}

		/** \brief Set the factor of magnification of the Hough space (f_hough).*/
		void SetHoughBBoxSizeFactor(const float houghBBoxSizeFactor){m_houghBBoxSizeFactor = houghBBoxSizeFactor;}

		//void VisualizeFeatureFrames(const std::vector<Feature3D>& features, vtkPolyData* originalMesh = nullptr);
		//void VisualizeAxis(vtkRenderer* renderer, const double origin[3], const double direction[3], double red, double green, double blue, double scale);


	protected:
		vtkPolyDataCollection*				m_cMeshes;
		int									m_idx_trg_prev;
		double								m_meanMeshRes;
		bool								m_verbose;
		

		std::vector<vtkTransform*>			m_vPairwiseTransforms;

		bool								m_useRandomDetector;
		I3DDetector*						m_ptrDetector;
		RandomDetectorParams				m_randomDetectorParams;
		FlatPoints3DDetectorParams			m_flatPoints3DDetectorParams;

		I3DDescriptor*						m_ptrDescriptor;
		LRFDescriptor_1_Params				m_LRFDescriptor_1_Params;
		std::vector<Desc>					m_vDescs;

		IMatcher*							m_ptrMatcher;
		LRFMatcher_1_Params					m_LRFMatcher_1_Params;
		std::vector< std::pair<int,int> >	m_vViewPairs;

		pstHough<unsigned short int, bool, pstHoughContinuousVoteStrategy, pstHoughNeighborhoodFindMaximaStrategy >* m_houghSpace;
		std::vector< std::vector<float> >	m_vvCentroidsWrtLRF;
		std::vector<double>					m_vMeshBBoxes;
		float								m_houghSigmaFactor;
		std::vector<float>					m_vMeshCentroids;
		float								m_houghBinSizeInMeshRes;
		float								m_houghBBoxSizeFactor;
		
		Ransac								m_RANSAC;
		RawRunDiagnostics				m_lastRawRunDiagnostics;
		


		void deallocate();

	};

}

#endif
