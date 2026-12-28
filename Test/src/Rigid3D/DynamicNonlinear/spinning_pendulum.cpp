//std
#include <cmath>

//Math
#include "Math/inc/Validation/Validator.hpp"

//FEA
#include "FEA/inc/Model.hpp"

#include "FEA/inc/Draw/Engine.hpp"

#include "FEA/inc/Mesh/Mesh.hpp"
#include "FEA/inc/Mesh/Nodes/DOF.hpp"
#include "FEA/inc/Mesh/Joints/Type.hpp"
#include "FEA/inc/Mesh/Elements/Type.hpp"
#include "FEA/inc/Mesh/Elements/Nodal/Nodal.hpp"

#include "FEA/inc/Boundary/Boundary.hpp"
#include "FEA/inc/Boundary/Loads/LoadCase.hpp"

#include "FEA/inc/Analysis/Analysis.hpp"
#include "FEA/inc/Analysis/Solvers/DynamicNonlinear.hpp"

//Test
#include "FEA/Test/inc/Rigid3D.hpp"

/*
	Rigid body with three point masses, linked by rigid joints to a fixed point. It falls from the horizontal while it spins
	around its long axis. The inertia of the body comes only from the masses, so the gyroscopic terms are all given by the
	joints. The reference is the integration of the Euler equations of the body.
*/

//data
static const double T = 5.00e+00;
static const double g = 9.81e+00;
static const double w1 = 1.00e+01;
static const double w3 = 2.00e+00;
static const double M[] = {2.00e+00, 1.00e+00, 1.00e+00};
static const double Z[][3] = {{1.00, 0, 0}, {1.00, 0.50, 0}, {1.00, 0, 0.30}};

void test::rigid3D::dynamic_nonlinear::spinning_pendulum(void)
{
	//data
	fea::Model model;
	math::validation::Validator validator;
	//types
	typedef fea::mesh::nodes::DOF dof;
	typedef fea::mesh::joints::Type joint;
	typedef fea::mesh::elements::Type element;
	const dof dofs[] = {dof::Translation_1, dof::Translation_2, dof::Translation_3};
	//nodes
	model.boundary()->create_load_case();
	model.mesh()->create_node(0, 0, 0);
	for(uint32_t i = 0; i < 3; i++)
	{
		model.mesh()->create_node(Z[i]);
		model.mesh()->create_joint(joint::Rigid3D, {0, i + 1});
		//masses
		for(uint32_t j = 0; j < 3; j++)
		{
			model.mesh()->create_element(element::Nodal, {i + 1});
			((fea::mesh::elements::Nodal*) model.mesh()->element(3 * i + j))->dof(dofs[j]);
			((fea::mesh::elements::Nodal*) model.mesh()->element(3 * i + j))->inertia(M[i]);
		}
		//weight
		model.boundary()->load_case(0)->create_load_node(i + 1, dof::Translation_3, -M[i] * g);
		//initials: v = w x z
		model.boundary()->create_initial(i + 1, dof::Translation_1, 0, -w3 * Z[i][1]);
		model.boundary()->create_initial(i + 1, dof::Translation_2, 0, w3 * Z[i][0] - w1 * Z[i][2]);
		model.boundary()->create_initial(i + 1, dof::Translation_3, 0, w1 * Z[i][1]);
	}
	model.boundary()->create_initial(0, dof::Rotation_1, 0, w1);
	model.boundary()->create_initial(0, dof::Rotation_3, 0, w3);
	//supports
	model.boundary()->create_support(0, dof::Translation_1);
	model.boundary()->create_support(0, dof::Translation_2);
	model.boundary()->create_support(0, dof::Translation_3);
	//loads
	model.boundary()->create_load_combination(0, false, 1);
	//setup
	model.analysis()->solver_dynamic_nonlinear()->enable();
	model.analysis()->solver_dynamic_nonlinear()->silent(true);
	model.analysis()->solver_dynamic_nonlinear()->time_max(T);
	model.analysis()->solver_dynamic_nonlinear()->step_max(5000);
	model.analysis()->solver_dynamic_nonlinear()->load_combination(0);
	model.analysis()->solver_dynamic_nonlinear()->watch_dof().node(2);
	model.analysis()->solver_dynamic_nonlinear()->watch_dof().dof(dof::Translation_3);
	//solve
	model.solve();
	//save
	model.save_results("Test/data/Rigid 3D/Dynamic Nonlinear/Spinning Pendulum");
	model.analysis()->solver_dynamic_nonlinear()->save("Test/data/Rigid 3D/Dynamic Nonlinear/Spinning Pendulum/data.txt", {
		{2, dof::Translation_1}, {2, dof::Translation_2}, {2, dof::Translation_3}
	});
	//validator
	for(uint32_t i = 0; i < 3; i++)
	{
		validator.create_item();
		validator.item(i)->load_numeric("Test/data/Rigid 3D/Dynamic Nonlinear/Spinning Pendulum/data.txt", 9, 3 * i);
		validator.item(i)->load_reference("Test/data/Rigid 3D/Dynamic Nonlinear/Spinning Pendulum/reference.dat", 0, i + 1);
	}
	//validate
	validator.validate();
	//draw
	fea::draw::Engine(&model).start();
	fea::draw::Engine::plot("Test/data/Rigid 3D/Dynamic Nonlinear/Spinning Pendulum/plot.gp");
}