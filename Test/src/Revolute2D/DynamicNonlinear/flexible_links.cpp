//std
#include <cmath>
#include <cstdio>

//Test
#include "FEA/Test/inc/Revolute2D.hpp"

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
#include "FEA/inc/Mesh/Joints/Type.hpp"
#include "FEA/inc/Mesh/Elements/Type.hpp"
#include "FEA/inc/Mesh/Elements/Mechanic/Beam2D.hpp"

#include "FEA/inc/Boundary/Boundary.hpp"
#include "FEA/inc/Boundary/Loads/Node.hpp"
#include "FEA/inc/Boundary/Loads/LoadCase.hpp"

#include "FEA/inc/Analysis/Analysis.hpp"
#include "FEA/inc/Analysis/Solvers/DynamicNonlinear.hpp"

/*
	Two flexible links joined by a hinge, without supports, thrown by a force and a torque that act on the lower end until
	t = 2.5. The links fold, open again and tumble freely.
	Proposed by Simo and Vu-Quoc, "On the dynamics of flexible beams under large overall motions - the plane case: part II",
	J. Appl. Mech. 53, 855-863, 1986. Data and published shapes: Iura and Atluri, "Dynamic analysis of planar flexible beams
	with finite rotations by using inertial and rotating frames", Comput. Struct. 55, 453-462, 1995, section 5.3.
	The rotational inertias of the paper, 10 and 1 per unit length, are not the ones of a section with these stiffnesses.
	The difference is given by a second layer of elements with rotational inertia and almost no stiffness or mass.
	The published values were digitized from the scanned figure 10, with an error of about 1% of the length. The figure is
	tilted by 2.7 degrees, so it was scaled and rotated to put the center of mass on its exact path. Some ends of the
	published shapes are hidden by other shapes, and are not included in the comparison.
*/

//data
static const uint32_t ne = 4;
static const uint32_t ns = 1000;
static const uint32_t nk = 50;
static const double T = 5.00e+00;
static const double L = 1.00e+01;
static const double M = 1.60e+02;
static const double F = 4.00e+01;
static const double Tl = 2.50e+00;
static const double E = 1.00e+06;
static const double EI = 1.00e+04;
static const double J[] = {1.00e+01, 1.00e+00};

static double load(double t)
{
	return t < Tl ? 1 : 0;
}

void test::revolute2D::dynamic_nonlinear::flexible_links(void)
{
	//data
	fea::Model model;
	math::validation::Validator validator;
	sections::Generic beam, layer;
	materials::Uniaxial beam_material, layer_material[2];
	//types
	typedef fea::mesh::nodes::DOF dof;
	typedef fea::mesh::joints::Type joint;
	typedef fea::mesh::elements::Type element;
	//nodes: lower and upper links, from the lower end
	for(uint32_t i = 0; i < 2 * ne + 2; i++)
	{
		const double s = (i <= ne ? i : i - 1) * L / ne / 2;
		model.mesh()->create_node(6 - 0.60 * s, 0.80 * s, 0);
	}
	//joint
	model.mesh()->create_joint(joint::Revolute2D, {ne, ne + 1});
	//sections
	beam.area(1);
	beam.shear_area(0, 2);
	beam.inertia(1, EI / E);
	layer.area(1.00e-09);
	layer.inertia(1, 1);
	layer.shear_area(0, 1.00e-09);
	beam_material.specific_mass(1);
	beam_material.elastic_modulus(E);
	for(uint32_t i = 0; i < 2; i++)
	{
		layer_material[i].elastic_modulus(1.00e-06);
		layer_material[i].specific_mass(J[i] - EI / E);
	}
	//elements
	for(uint32_t i = 0; i < 4 * ne; i++)
	{
		const uint32_t k = i % (2 * ne) / ne;
		const uint32_t j = i % (2 * ne) + k;
		model.mesh()->create_element(element::Beam2D, {j, j + 1});
		((fea::mesh::elements::Beam2D*) model.mesh()->element(i))->section(i < 2 * ne ? &beam : &layer);
		((fea::mesh::elements::Beam2D*) model.mesh()->element(i))->material(i < 2 * ne ? &beam_material : &layer_material[k]);
	}
	fea::mesh::elements::Beam::shear(true);
	//loads
	model.boundary()->create_load_case();
	model.boundary()->create_load_combination(0, false, 1);
	model.boundary()->load_case(0)->create_load_node(0, dof::Rotation_3, -M);
	model.boundary()->load_case(0)->create_load_node(0, dof::Translation_1, F);
	model.boundary()->load_case(0)->load_node(0)->time_function(load);
	model.boundary()->load_case(0)->load_node(1)->time_function(load);
	//setup
	model.analysis()->solver_dynamic_nonlinear()->enable();
	model.analysis()->solver_dynamic_nonlinear()->silent(true);
	model.analysis()->solver_dynamic_nonlinear()->time_max(T);
	model.analysis()->solver_dynamic_nonlinear()->step_max(ns);
	model.analysis()->solver_dynamic_nonlinear()->load_combination(0);
	model.analysis()->solver_dynamic_nonlinear()->watch_dof().node(ne);
	model.analysis()->solver_dynamic_nonlinear()->watch_dof().dof(dof::Translation_2);
	model.analysis()->solver_dynamic_nonlinear()->convergence().tolerance(1.00e-05);
	model.analysis()->solver_dynamic_nonlinear()->convergence().type_set(math::solvers::Convergence::Type::Fixed);
	//solve
	model.solve();
	fea::mesh::elements::Beam::shear(false);
	//save
	FILE* file = fopen("Test/data/Revolute 2D/Dynamic Nonlinear/Flexible Links/shapes.txt", "w");
	for(uint32_t i = 0; i < model.analysis()->solver_dynamic_nonlinear()->step(); i += nk)
	{
		for(uint32_t j = 0; j < 2 * ne + 2; j++)
		{
			const fea::mesh::nodes::Node* node = model.mesh()->node(j);
			const double x1 = node->position()[0] + node->state(dof::Translation_1, i);
			const double x2 = node->position()[1] + node->state(dof::Translation_2, i);
			fprintf(file, "%+.6e %+.6e %+.6e\n", i * T / ns, x1, x2);
		}
		fprintf(file, "\n");
	}
	fclose(file);
	model.save_results("Test/data/Revolute 2D/Dynamic Nonlinear/Flexible Links");
	model.analysis()->solver_dynamic_nonlinear()->save("Test/data/Revolute 2D/Dynamic Nonlinear/Flexible Links/data.txt", {
		{0, dof::Translation_1}, {0, dof::Translation_2}, {ne, dof::Translation_1}, {ne, dof::Translation_2}, 
		{2 * ne + 1, dof::Translation_1}, {2 * ne + 1, dof::Translation_2}
	});
	//validator: lower end, joint and upper end
	const char* paths[] = {
		"Test/data/Revolute 2D/Dynamic Nonlinear/Flexible Links/published-lower.dat",
		"Test/data/Revolute 2D/Dynamic Nonlinear/Flexible Links/published-joint.dat",
		"Test/data/Revolute 2D/Dynamic Nonlinear/Flexible Links/published-upper.dat"
	};
	for(uint32_t i = 0; i < 6; i++)
	{
		validator.create_item();
		validator.item(i)->tolerance(2.00e-02);
		if(i == 0) validator.item(i)->adjuster_numeric([](double&, double& u){ u += 6; });
		if(i == 2) validator.item(i)->adjuster_numeric([](double&, double& u){ u += 3; });
		if(i == 3) validator.item(i)->adjuster_numeric([](double&, double& u){ u += 4; });
		if(i == 5) validator.item(i)->adjuster_numeric([](double&, double& u){ u += 8; });
		validator.item(i)->load_numeric("Test/data/Revolute 2D/Dynamic Nonlinear/Flexible Links/data.txt", 18, 3 * i);
		validator.item(i)->load_reference(paths[i / 2], 0, i % 2 + 1);
	}
	//validate
	validator.validate();
	//draw
	fea::draw::Engine(&model).start();
	fea::draw::Engine::plot("Test/data/Revolute 2D/Dynamic Nonlinear/Flexible Links/plot.gp");
}