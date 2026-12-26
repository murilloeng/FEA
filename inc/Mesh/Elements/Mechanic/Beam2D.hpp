#pragma once

//Math
#include "Math/inc/Linear/Matrix.hpp"

//FEA
#include "FEA/inc/Mesh/Elements/Mechanic/Beam.hpp"

namespace fea
{
	namespace mesh
	{
		namespace elements
		{
			class Beam2D : public Beam
			{
			private:
				//constructor
				Beam2D(void);

				//destructor
				~Beam2D(void) = default;

				//structs
				struct Data
				{
					math::Mat2 m_Kp;
					math::Mat3 m_Ks;
					math::Mat6 m_G;
					math::Vec3 m_es, m_ss;
					math::Matrix<2, 3> m_A;
					math::Matrix<3, 6> m_B;
					math::Vec2 m_ep, m_sp, m_xr, m_an, m_bn;
				};

			public:
				//data
				double curvature(double);
				double curvature(void) const;

			private:
				//data
				uint32_t force_set(void) const override;
				uint32_t stress_set(void) const override;
				uint32_t dof_set(uint32_t) const override;

				//draw
				void draw_frames(const draw::Data&, math::Vec3*, math::Mat3*) const override;

				//analysis
				void check(void) override;
				void setup(void) override;
				void compute(analysis::Data&) override;
				void compute_forces(double*, const double*) override;

				//compute
				void compute_shear(Data&);
				void compute_section(Data&);
				void compute_strains(Data&);
				void compute_strains_hessian(Data&);
				void compute_strains_gradient(Data&);
				void compute_inertia(analysis::Data&) const;

				//data
				double m_qr;
				math::Mat3 m_Ks;
				double m_curvature;

				//friends
				friend class fea::mesh::Mesh;
			};
		}
	}
}