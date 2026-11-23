# Golden table for T7 (old implementation)

Create `old_impl_table.csv` here (or point `UAVMESH_GOLDEN` at it) with values printed by the OLD
`uav_mesh_eval.cc` for a grid of distances, heights, bands and sea states. `make test` then compares
them (tolerance given per row; use 0.1 for dB values). Until the file exists T7 reports PENDING.

Row formats ('#' comments allowed):

    two_ray,f_ghz,h1_m,h2_m,d_m,seaState,polV,tempC,salPpt,expected_loss_db,tol_db
    eps_re,f_ghz,tempC,salPpt,expected,tol          (eps' of eps = eps' - j eps'')
    eps_im,f_ghz,tempC,salPpt,expected,tol          (eps'' as a positive number)
    ament,rmsH_m,psi_rad,f_ghz,expected,tol
    nakagami_m,k_db,expected,tol
    point_loss,err_deg,gain_dbi,expected_db,tol
    mean_point,sigma_deg,gain_dbi,expected_db,tol
    outage,mean_snr_db,req_snr_db,m,expected,tol
