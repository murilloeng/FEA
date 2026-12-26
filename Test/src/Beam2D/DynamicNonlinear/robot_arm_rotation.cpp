//std
#include <cmath>

//Test
#include "FEA/Test/inc/Beam2D.hpp"

//Sections
#include "Sections/inc/Generic.hpp"

//Materials
#include "Materials/inc/Mechanic/Uniaxial.hpp"

//Math
#include "Math/inc/Validation/Validator.hpp"

//FEA
#include "FEA/inc/Model.hpp"

#include "FEA/inc/Draw/Engine.hpp"

#include "FEA/inc/Mesh/Mesh.hpp"
#include "FEA/inc/Mesh/Nodes/DOF.hpp"
#include "FEA/inc/Mesh/Nodes/Node.hpp"
#include "FEA/inc/Mesh/Elements/Type.hpp"
#include "FEA/inc/Mesh/Elements/Mechanic/Beam2D.hpp"

#include "FEA/inc/Boundary/Boundary.hpp"
#include "FEA/inc/Boundary/Supports/Support.hpp"

#include "FEA/inc/Analysis/Analysis.hpp"
#include "FEA/inc/Analysis/Solvers/DynamicNonlinear.hpp"

using dof = fea::mesh::nodes::DOF;

/*
	Flexible robot arm hinged at one end, where the rotation grows linearly to 1.5 rad and is then kept constant.
	Data and published shapes: Simo and Vu-Quoc, "A novel approach to the dynamics of flexible beams under large overall
	motions - the plane case", report UCB/ERL M85/63, 1985.
	The rotational inertia of the paper, 10 per unit length, is not the one of a section with these stiffnesses. The
	difference is given by a second layer of elements with rotational inertia and almost no stiffness or mass.
	The paper says that the rotation stops at t = 2.5, but its figures show it stopping at t = 5.0, which is used here.
	The paper integrates this example with a time step of 0.5. The same step is used, because it affects the results.
	The published values were digitized from the scanned figures, with an error of about 1% of the length.
*/

//data
static const uint32_t ne = 10;
static const uint32_t ns = 18;
static const uint32_t nk = 1;
static const double T = 9.00e+00;
static const double Ts = 5.00e+00;
static const double q = 1.50e+00;
static const double L = 1.00e+01;
static const double E = 1.00e+04;
static const double EI = 1.00e+03;

void test::beam2D::dynamic_nonlinear::robot_arm_rotation(void)
{
	//data
	fea::Model model;
	sections::Generic beam, layer;
	math::validation::Validator validator;
	materials::Uniaxial beam_material, layer_material;
	//nodes
	for(uint32_t i = 0; i <= ne; i++)
	{
		model.mesh()->create_node(i * L / ne, 0, 0);
	}
	//sections
	beam.area(1);
	beam.shear_area(0, 2);
	beam.inertia(1, EI / E);
	layer.area(1.00e-09);
	layer.inertia(1, 1);
	layer.shear_area(0, 1.00e-09);
	beam_material.specific_mass(1);
	beam_material.elastic_modulus(E);
	layer_material.elastic_modulus(1.00e-06);
	layer_material.specific_mass(10 - EI / E);
	//elements
	for(uint32_t i = 0; i < 2 * ne; i++)
	{
		const uint32_t j = i % ne;
		model.mesh()->create_element(fea::mesh::elements::Type::Beam2D, {j, j + 1});
		((fea::mesh::elements::Beam2D*) model.mesh()->element(i))->section(i < ne ? &beam : &layer);
		((fea::mesh::elements::Beam2D*) model.mesh()->element(i))->material(i < ne ? &beam_material : &layer_material);
	}
	fea::mesh::elements::Beam::shear(true);
	//supports
	model.boundary()->create_support(0, dof::Rotation_3);
	model.boundary()->create_support(0, dof::Translation_1);
	model.boundary()->create_support(0, dof::Translation_2);
	model.boundary()->support(0)->state([](double t){ return q * fmin(t / Ts, 1); });
	model.boundary()->support(0)->velocity([](double t){ return t < Ts ? q / Ts : 0; });
	//setup
	model.analysis()->solver_dynamic_nonlinear()->enable();
	model.analysis()->solver_dynamic_nonlinear()->silent(true);
	model.analysis()->solver_dynamic_nonlinear()->time_max(T);
	model.analysis()->solver_dynamic_nonlinear()->step_max(ns);
	model.analysis()->solver_dynamic_nonlinear()->watch_dof().node(ne);
	model.analysis()->solver_dynamic_nonlinear()->watch_dof().dof(dof::Translation_2);
	model.analysis()->solver_dynamic_nonlinear()->convergence().tolerance(1.00e-06);
	model.analysis()->solver_dynamic_nonlinear()->convergence().type_set(math::solvers::Convergence::Type::Fixed);
	//solve
	model.solve();
	fea::mesh::elements::Beam::shear(false);
	//save
	FILE* file = fopen("Test/data/Beam 2D/Dynamic Nonlinear/Robot Arm Rotation/shapes.txt", "w");
	for(uint32_t i = 0; i < model.analysis()->solver_dynamic_nonlinear()->step(); i += nk)
	{
		for(uint32_t j = 0; j <= ne; j++)
		{
			const fea::mesh::nodes::Node* node = model.mesh()->node(j);
			const double x1 = node->position()[0] + node->state(dof::Translation_1, i);
			const double x2 = node->position()[1] + node->state(dof::Translation_2, i);
			fprintf(file, "%+.6e %+.6e %+.6e\n", i * T / ns, x1, x2);
		}
		fprintf(file, "\n");
	}
	fclose(file);
	model.save_results("Test/data/Beam 2D/Dynamic Nonlinear/Robot Arm Rotation");
	model.analysis()->solver_dynamic_nonlinear()->save("Test/data/Beam 2D/Dynamic Nonlinear/Robot Arm Rotation/data.txt", {
		{ne, dof::Translation_1}, {ne, dof::Translation_2}
	});
	//validator
	for(uint32_t i = 0; i < 2; i++)
	{
		validator.create_item();
		if(i == 0) validator.item(i)->adjuster_numeric([](double&, double& u){ u += L; });
		validator.item(i)->load_numeric("Test/data/Beam 2D/Dynamic Nonlinear/Robot Arm Rotation/data.txt", 6, 3 * i);
		validator.item(i)->load_reference("Test/data/Beam 2D/Dynamic Nonlinear/Robot Arm Rotation/published.dat", 0, i + 1);
	}
	//validate
	validator.validate();
	//draw
	fea::draw::Engine(&model).start();
	fea::draw::Engine::plot("Test/data/Beam 2D/Dynamic Nonlinear/Robot Arm Rotation/plot.gp");
}