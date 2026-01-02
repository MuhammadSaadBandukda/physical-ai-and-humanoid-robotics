/**
 * Auth Button Component
 *
 * Shows login button when not authenticated,
 * or user menu with logout when authenticated.
 */

import React, { useState } from 'react';
import { useAuth } from '../../context/AuthContext';
import LoginModal from './LoginModal';
import SignupModal from './SignupModal';
import styles from './AuthButton.module.css';

const AuthButton: React.FC = () => {
  const { user, logout } = useAuth();
  const [showLoginModal, setShowLoginModal] = useState(false);
  const [showSignupModal, setShowSignupModal] = useState(false);
  const [showUserMenu, setShowUserMenu] = useState(false);

  const handleLogout = async () => {
    setShowUserMenu(false);
    await logout();
  };

  const handleSwitchToSignup = () => {
    setShowLoginModal(false);
    setShowSignupModal(true);
  };

  const handleSwitchToLogin = () => {
    setShowSignupModal(false);
    setShowLoginModal(true);
  };

  if (!user) {
    // Not authenticated - show login button
    return (
      <>
        <button
          className={styles.loginButton}
          onClick={() => setShowLoginModal(true)}
        >
          Login
        </button>

        <LoginModal
          isOpen={showLoginModal}
          onClose={() => setShowLoginModal(false)}
          onSwitchToSignup={handleSwitchToSignup}
        />

        <SignupModal
          isOpen={showSignupModal}
          onClose={() => setShowSignupModal(false)}
          onSwitchToLogin={handleSwitchToLogin}
        />
      </>
    );
  }

  // Authenticated - show user menu
  return (
    <div className={styles.userMenuContainer}>
      <button
        className={styles.userButton}
        onClick={() => setShowUserMenu(!showUserMenu)}
      >
        <span className={styles.userAvatar}>
          {user.name.charAt(0).toUpperCase()}
        </span>
        <span className={styles.userName}>{user.name}</span>
      </button>

      {showUserMenu && (
        <div className={styles.userMenu}>
          <div className={styles.userInfo}>
            <div className={styles.userEmail}>{user.email}</div>
            <div className={styles.userHardware}>
              {user.hardware_profile === 'rtx' ? 'NVIDIA RTX' : 'Jetson'}
            </div>
          </div>
          <div className={styles.menuDivider} />
          <button className={styles.menuItem} onClick={handleLogout}>
            Logout
          </button>
        </div>
      )}

      {showUserMenu && (
        <div
          className={styles.menuBackdrop}
          onClick={() => setShowUserMenu(false)}
        />
      )}
    </div>
  );
};

export default AuthButton;
